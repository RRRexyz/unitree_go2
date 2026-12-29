#pragma once

#include "preprocess.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <limits>
#include <sensor_msgs/msg/imu.hpp>

namespace mid360 {
using Stamp = std::int64_t;
constexpr Stamp second = 1000000000LL;
constexpr Stamp max_imu_step = 50000000;
constexpr Stamp max_lidar_gap = 300000000;
constexpr Stamp frame_overlap = 2000000;

inline Stamp stamp(const builtin_interfaces::msg::Time &value)
{
    return value.sec < 0 || value.nanosec >= second
        ? 0 : Stamp{value.sec} * second + value.nanosec;
}

struct TimedCloud {
    Stamp begin = 0;
    Stamp end = 0;
    PointCloudXYZI::Ptr points;
};

template <typename Value>
Value field_value(const std::uint8_t *bytes, bool swap)
{
    Value value;
    if (swap)
        std::reverse_copy(bytes, bytes + sizeof(Value), reinterpret_cast<std::uint8_t *>(&value));
    else
        std::memcpy(&value, bytes, sizeof(Value));
    return value;
}

// Livox PointCloud2 stores absolute nanoseconds in an unaligned FLOAT64.
// Determine the frame interval from packet timestamps before spatial filtering.
inline bool read_cloud(const sensor_msgs::msg::PointCloud2 &message, double blind, TimedCloud &result)
{
    using Field = sensor_msgs::msg::PointField;
    const Stamp header = stamp(message.header.stamp);
    const auto count = std::uint64_t{message.width} * message.height;
    if (header <= 0 || count == 0 || count > 1000000 ||
        message.row_step < std::uint64_t{message.width} * message.point_step ||
        message.data.size() != std::uint64_t{message.row_step} * message.height)
        return false;

    auto offset = [&message](const char *name, unsigned type, std::size_t size) {
        const auto i = std::find_if(message.fields.begin(), message.fields.end(),
            [name](const Field &field) { return field.name == name; });
        return i != message.fields.end() && i->datatype == type && i->count == 1 &&
            std::uint64_t{i->offset} + size <= message.point_step ? static_cast<int>(i->offset) : -1;
    };
    const std::array<int, 3> xyz{{offset("x", Field::FLOAT32, 4), offset("y", Field::FLOAT32, 4),
                                  offset("z", Field::FLOAT32, 4)}};
    const int time = offset("timestamp", Field::FLOAT64, 8);
    int intensity = offset("intensity", Field::FLOAT32, 4);
    if (intensity < 0)
        intensity = offset("reflectivity", Field::FLOAT32, 4);
    if (*std::min_element(xyz.begin(), xyz.end()) < 0 || time < 0)
        return false;

    const std::uint16_t marker = 1;
    const bool swap = message.is_bigendian != (*reinterpret_cast<const std::uint8_t *>(&marker) == 0);
    auto point_stamp = [&](const std::uint8_t *bytes) -> Stamp {
        const double value = field_value<double>(bytes + time, swap);
        if (!std::isfinite(value) || value < header - frame_overlap || value > header + 150000000)
            return 0;
        return std::llround(value);
    };
    auto visit = [&](auto &&callback) {
        for (std::size_t row = 0; row < message.height; ++row) {
            const auto *bytes = message.data.data() + row * message.row_step;
            for (std::size_t column = 0; column < message.width; ++column, bytes += message.point_step) {
                const auto time_ns = point_stamp(bytes);
                if (time_ns != 0)
                    callback(bytes, time_ns);
            }
        }
    };
    Stamp begin = std::numeric_limits<Stamp>::max();
    Stamp end = 0;
    visit([&](const std::uint8_t *, Stamp ns) {
        begin = std::min(begin, ns);
        end = std::max(end, ns);
    });
    if (end == 0 || std::abs(begin - header) > frame_overlap || end - begin < 50000000 ||
        end - begin > 150000000)
        return false;

    PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
    cloud->reserve(count);
    visit([&](const std::uint8_t *bytes, Stamp ns) {
        PointType point{};
        point.x = field_value<float>(bytes + xyz[0], swap);
        point.y = field_value<float>(bytes + xyz[1], swap);
        point.z = field_value<float>(bytes + xyz[2], swap);
        const double squared_range = point.getVector3fMap().squaredNorm();
        if (std::isfinite(squared_range) && squared_range > blind * blind) {
            point.intensity = intensity >= 0 ? field_value<float>(bytes + intensity, swap) : 0.0f;
            if (!std::isfinite(point.intensity))
                point.intensity = 0.0f;
            point.curvature = static_cast<float>((ns - begin) * 1e-6);
            cloud->push_back(point);
        }
    });
    if (cloud->empty())
        return false;
    result = {begin, end, std::move(cloud)};
    return true;
}

using Imu = sensor_msgs::msg::Imu;
using ImuQueue = std::deque<Imu::ConstSharedPtr>;

inline Imu::ConstSharedPtr interpolate(const Imu::ConstSharedPtr &left,
                                      const Imu::ConstSharedPtr &right, Stamp at)
{
    const auto start = stamp(left->header.stamp);
    const auto end = stamp(right->header.stamp);
    if (start == at)
        return left;
    if (end == at)
        return right;
    const double ratio = static_cast<double>(at - start) / (end - start);
    auto result = std::make_shared<Imu>(*left);
    const auto blend = [ratio](const auto &first, const auto &last, auto &output) {
        output.x = first.x + ratio * (last.x - first.x);
        output.y = first.y + ratio * (last.y - first.y);
        output.z = first.z + ratio * (last.z - first.z);
    };
    blend(left->angular_velocity, right->angular_velocity, result->angular_velocity);
    blend(left->linear_acceleration, right->linear_acceleration, result->linear_acceleration);
    result->header.stamp = rclcpp::Time(at);
    return result;
}

// Include precisely the integration endpoints, leaving the raw bracketing IMUs
// in the input history until they cannot be needed by the next frame.
inline bool covered_imu(const ImuQueue &history, Stamp start, Stamp end,
                        ImuQueue &samples, Stamp &maximum_step)
{
    auto edge_at = [&history](Stamp time) {
        return std::lower_bound(history.begin(), history.end(), time,
            [](const auto &item, Stamp value) { return stamp(item->header.stamp) < value; });
    };
    const auto left = edge_at(start);
    const auto right = edge_at(end);
    const auto bracketed = [&history](auto sample, Stamp time) {
        return sample != history.end() && (stamp((*sample)->header.stamp) == time ||
            (sample != history.begin() &&
             stamp((*sample)->header.stamp) - stamp((*std::prev(sample))->header.stamp) <= max_imu_step));
    };
    if (start >= end || !bracketed(left, start) || !bracketed(right, end))
        return false;

    const auto boundary = [](auto sample, Stamp time) {
        return stamp((*sample)->header.stamp) == time ? *sample : interpolate(*std::prev(sample), *sample, time);
    };
    samples.clear();
    samples.push_back(boundary(left, start));
    for (auto i = left; i < right; ++i) {
        if (stamp((*i)->header.stamp) > start)
            samples.push_back(*i);
    }
    samples.push_back(boundary(right, end));
    for (std::size_t i = 1; i < samples.size(); ++i) {
        const auto delta = stamp(samples[i]->header.stamp) - stamp(samples[i - 1]->header.stamp);
        if (delta <= 0 || delta > max_imu_step)
            return false;
        maximum_step = std::max(maximum_step, delta);
    }
    return true;
}

inline bool stationary_window(const ImuQueue &input, double gravity_norm, ImuQueue &window)
{
    if (input.empty())
        return false;
    const auto oldest = stamp(input.back()->header.stamp) - second / 2;
    const auto first = std::lower_bound(input.begin(), input.end(), oldest,
        [](const auto &sample, Stamp value) { return stamp(sample->header.stamp) < value; });
    if (std::distance(first, input.end()) < 80 || stamp((*first)->header.stamp) - oldest > 20000000)
        return false;

    std::vector<double> gyro;
    double acc_sum = 0, acc_sq = 0;
    for (auto i = first; i != input.end(); ++i) {
        const auto &w = (*i)->angular_velocity;
        const auto &a = (*i)->linear_acceleration;
        const auto magnitude = std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
        gyro.push_back(std::sqrt(w.x * w.x + w.y * w.y + w.z * w.z));
        acc_sum += magnitude;
        acc_sq += magnitude * magnitude;
    }
    const auto p95 = gyro.begin() + (gyro.size() - 1) * 95 / 100;
    std::nth_element(gyro.begin(), p95, gyro.end());
    const auto acc_mean = acc_sum / gyro.size();
    const auto acc_std = std::sqrt(std::max(0.0, acc_sq / gyro.size() - acc_mean * acc_mean));
    if (*p95 >= 0.05 || std::abs(acc_mean - gravity_norm) >= 0.08 * gravity_norm ||
        acc_std / acc_mean >= 0.03)
        return false;
    window.assign(first, input.end());
    return true;
}
}  // namespace mid360
