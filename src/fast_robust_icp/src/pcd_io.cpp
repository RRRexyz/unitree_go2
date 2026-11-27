// PCD 文件读写实现，见 pcd_io.h 的格式说明。
//
// LZF 解压部分移植自 liblzf（Marc Lehmann 等，BSD 许可），仅保留 binary_compressed
// 需要的解压方向；PCD 的压缩布局是"按字段分块"（先把所有点的 x 排完，再排 y，……），
// 解压后需要按字段偏移重新拼回逐点记录。

#include "fast_robust_icp/pcd_io.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <sstream>
#include <string>
#include <vector>

namespace fast_robust_icp
{
namespace
{

/// 单个字段的描述（对应 PCD 头里 FIELDS / SIZE / TYPE / COUNT 四行的同一列）
struct FieldSpec
{
  std::string name;
  int size = 4;      ///< 单个分量的字节数：1 / 2 / 4 / 8
  char type = 'F';   ///< F = float，I = 有符号整数，U = 无符号整数
  int count = 1;     ///< 该字段的分量个数
  std::size_t offset = 0;  ///< 在逐点记录中的字节偏移

  std::size_t bytes() const {return static_cast<std::size_t>(size) * static_cast<std::size_t>(count);}
};

struct PcdHeader
{
  std::vector<FieldSpec> fields;
  std::size_t points = 0;
  std::size_t point_step = 0;
  std::string data;  ///< ascii / binary / binary_compressed
};

/// 安全上限，避免被畸形文件里的超大点数拖垮内存
constexpr std::size_t kMaxPoints = 50000000;
constexpr std::size_t kMaxPointStep = 1 << 20;
constexpr unsigned long long kMaxRecordBytes = 6ULL * 1024ULL * 1024ULL * 1024ULL;

std::string to_upper(std::string text)
{
  std::transform(
    text.begin(), text.end(), text.begin(),
    [](unsigned char c) {return static_cast<char>(std::toupper(c));});
  return text;
}

std::string to_lower(std::string text)
{
  std::transform(
    text.begin(), text.end(), text.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  return text;
}

std::vector<std::string> split_tokens(const std::string & line)
{
  std::vector<std::string> tokens;
  std::size_t pos = 0;
  while (pos < line.size()) {
    while (pos < line.size() && std::isspace(static_cast<unsigned char>(line[pos])) != 0) {
      ++pos;
    }
    const std::size_t begin = pos;
    while (pos < line.size() && std::isspace(static_cast<unsigned char>(line[pos])) == 0) {
      ++pos;
    }
    if (pos > begin) {
      tokens.push_back(line.substr(begin, pos - begin));
    }
  }
  return tokens;
}

bool parse_unsigned(const std::string & token, std::size_t * value)
{
  if (token.empty()) {
    return false;
  }
  char * end = nullptr;
  const unsigned long long parsed = std::strtoull(token.c_str(), &end, 10);
  if (end == token.c_str() || *end != '\0') {
    return false;
  }
  *value = static_cast<std::size_t>(parsed);
  return true;
}

bool parse_int(const std::string & token, int * value)
{
  if (token.empty()) {
    return false;
  }
  char * end = nullptr;
  const long parsed = std::strtol(token.c_str(), &end, 10);
  if (end == token.c_str() || *end != '\0') {
    return false;
  }
  *value = static_cast<int>(parsed);
  return true;
}

/// 解析 PCD 头。成功时文件流停在数据段开头。
bool parse_header(std::ifstream & input, PcdHeader * header, std::string * error)
{
  std::vector<std::string> field_names;
  std::vector<int> sizes;
  std::vector<char> types;
  std::vector<int> counts;
  std::size_t width = 0;
  std::size_t height = 1;
  std::size_t points = 0;
  bool has_points = false;
  bool has_data = false;

  std::string line;
  int line_count = 0;
  while (std::getline(input, line)) {
    if (++line_count > 2048) {
      *error = "PCD 头异常：超过 2048 行还没读到 DATA";
      return false;
    }
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    const std::vector<std::string> tokens = split_tokens(line);
    if (tokens.empty() || tokens[0].empty() || tokens[0][0] == '#') {
      continue;
    }
    const std::string key = to_upper(tokens[0]);

    if (key == "FIELDS") {
      field_names.assign(tokens.begin() + 1, tokens.end());
    } else if (key == "SIZE") {
      sizes.clear();
      for (std::size_t i = 1; i < tokens.size(); ++i) {
        int value = 0;
        if (!parse_int(tokens[i], &value)) {
          *error = "PCD 头 SIZE 行有非法数值：" + tokens[i];
          return false;
        }
        sizes.push_back(value);
      }
    } else if (key == "TYPE") {
      types.clear();
      for (std::size_t i = 1; i < tokens.size(); ++i) {
        if (tokens[i].size() != 1) {
          *error = "PCD 头 TYPE 行有非法取值：" + tokens[i];
          return false;
        }
        types.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(tokens[i][0]))));
      }
    } else if (key == "COUNT") {
      counts.clear();
      for (std::size_t i = 1; i < tokens.size(); ++i) {
        int value = 0;
        if (!parse_int(tokens[i], &value)) {
          *error = "PCD 头 COUNT 行有非法数值：" + tokens[i];
          return false;
        }
        counts.push_back(value);
      }
    } else if (key == "WIDTH") {
      if (tokens.size() < 2 || !parse_unsigned(tokens[1], &width)) {
        *error = "PCD 头 WIDTH 行有非法数值";
        return false;
      }
    } else if (key == "HEIGHT") {
      if (tokens.size() < 2 || !parse_unsigned(tokens[1], &height)) {
        *error = "PCD 头 HEIGHT 行有非法数值";
        return false;
      }
    } else if (key == "POINTS") {
      if (tokens.size() < 2 || !parse_unsigned(tokens[1], &points)) {
        *error = "PCD 头 POINTS 行有非法数值";
        return false;
      }
      has_points = true;
    } else if (key == "DATA") {
      if (tokens.size() < 2) {
        *error = "PCD 头 DATA 行缺少取值";
        return false;
      }
      header->data = to_lower(tokens[1]);
      has_data = true;
      break;
    }
    // VERSION / VIEWPOINT 等其它行忽略
  }

  if (!has_data) {
    *error = "PCD 头里没有 DATA 行（文件可能被截断或不是 PCD）";
    return false;
  }
  if (header->data != "ascii" && header->data != "binary" && header->data != "binary_compressed") {
    *error = "不支持的 PCD DATA 类型：" + header->data + "（只支持 ascii / binary / binary_compressed）";
    return false;
  }
  if (field_names.empty()) {
    *error = "PCD 头缺少 FIELDS 行";
    return false;
  }
  if (sizes.size() != field_names.size() || types.size() != field_names.size()) {
    *error = "PCD 头的 FIELDS / SIZE / TYPE 列数不一致";
    return false;
  }
  if (!counts.empty() && counts.size() != field_names.size()) {
    *error = "PCD 头的 FIELDS / COUNT 列数不一致";
    return false;
  }
  if (counts.empty()) {
    counts.assign(field_names.size(), 1);
  }

  header->fields.clear();
  std::size_t offset = 0;
  for (std::size_t i = 0; i < field_names.size(); ++i) {
    FieldSpec field;
    field.name = field_names[i];
    field.size = sizes[i];
    field.type = types[i];
    field.count = counts[i];
    if (field.size != 1 && field.size != 2 && field.size != 4 && field.size != 8) {
      *error = "PCD 字段 " + field.name + " 的 SIZE=" + std::to_string(field.size) + " 非法";
      return false;
    }
    if (field.type != 'F' && field.type != 'I' && field.type != 'U') {
      *error = "PCD 字段 " + field.name + " 的 TYPE 非法";
      return false;
    }
    if (field.count < 1) {
      *error = "PCD 字段 " + field.name + " 的 COUNT 非法";
      return false;
    }
    field.offset = offset;
    offset += field.bytes();
    header->fields.push_back(field);
  }
  header->point_step = offset;
  if (header->point_step == 0 || header->point_step > kMaxPointStep) {
    *error = "PCD 的逐点记录长度异常：" + std::to_string(header->point_step) + " 字节";
    return false;
  }

  if (!has_points) {
    if (width == 0) {
      *error = "PCD 头缺少 POINTS（也没有可用的 WIDTH / HEIGHT）";
      return false;
    }
    points = width * height;
  }
  if (points == 0) {
    *error = "PCD 点数为 0";
    return false;
  }
  if (points > kMaxPoints) {
    *error = "PCD 点数过大：" + std::to_string(points);
    return false;
  }
  header->points = points;
  return true;
}

/// 把 ascii 里的一个数值按字段类型写进逐点记录
bool store_ascii_value(
  const FieldSpec & field, const std::string & token, std::uint8_t * destination,
  std::string * error)
{
  if (field.type == 'F') {
    char * end = nullptr;
    const double value = std::strtod(token.c_str(), &end);
    if (token.empty() || end == token.c_str()) {
      *error = "PCD 数据里有非法数值：" + token;
      return false;
    }
    if (field.size == 4) {
      const float narrowed = static_cast<float>(value);
      std::memcpy(destination, &narrowed, sizeof(float));
    } else {
      std::memcpy(destination, &value, sizeof(double));
    }
    return true;
  }

  char * end = nullptr;
  if (field.type == 'I') {
    const long long value = std::strtoll(token.c_str(), &end, 10);
    if (token.empty() || end == token.c_str()) {
      *error = "PCD 数据里有非法整数：" + token;
      return false;
    }
    switch (field.size) {
      case 1: {const std::int8_t v = static_cast<std::int8_t>(value); std::memcpy(destination, &v, 1); break;}
      case 2: {const std::int16_t v = static_cast<std::int16_t>(value); std::memcpy(destination, &v, 2); break;}
      case 4: {const std::int32_t v = static_cast<std::int32_t>(value); std::memcpy(destination, &v, 4); break;}
      default: {const std::int64_t v = static_cast<std::int64_t>(value); std::memcpy(destination, &v, 8); break;}
    }
    return true;
  }

  const unsigned long long value = std::strtoull(token.c_str(), &end, 10);
  if (token.empty() || end == token.c_str()) {
    *error = "PCD 数据里有非法无符号整数：" + token;
    return false;
  }
  switch (field.size) {
    case 1: {const std::uint8_t v = static_cast<std::uint8_t>(value); std::memcpy(destination, &v, 1); break;}
    case 2: {const std::uint16_t v = static_cast<std::uint16_t>(value); std::memcpy(destination, &v, 2); break;}
    case 4: {const std::uint32_t v = static_cast<std::uint32_t>(value); std::memcpy(destination, &v, 4); break;}
    default: {const std::uint64_t v = static_cast<std::uint64_t>(value); std::memcpy(destination, &v, 8); break;}
  }
  return true;
}

/// 从逐点记录里读出一个标量（浮点 / 整数都按 double 返回）
double read_scalar(const std::uint8_t * record, const FieldSpec & field)
{
  const std::uint8_t * source = record + field.offset;
  if (field.type == 'F') {
    if (field.size == 4) {
      float value = 0.0F;
      std::memcpy(&value, source, sizeof(float));
      return static_cast<double>(value);
    }
    double value = 0.0;
    std::memcpy(&value, source, sizeof(double));
    return value;
  }
  if (field.type == 'I') {
    switch (field.size) {
      case 1: {std::int8_t v = 0; std::memcpy(&v, source, 1); return static_cast<double>(v);}
      case 2: {std::int16_t v = 0; std::memcpy(&v, source, 2); return static_cast<double>(v);}
      case 4: {std::int32_t v = 0; std::memcpy(&v, source, 4); return static_cast<double>(v);}
      default: {std::int64_t v = 0; std::memcpy(&v, source, 8); return static_cast<double>(v);}
    }
  }
  switch (field.size) {
    case 1: {std::uint8_t v = 0; std::memcpy(&v, source, 1); return static_cast<double>(v);}
    case 2: {std::uint16_t v = 0; std::memcpy(&v, source, 2); return static_cast<double>(v);}
    case 4: {std::uint32_t v = 0; std::memcpy(&v, source, 4); return static_cast<double>(v);}
    default: {std::uint64_t v = 0; std::memcpy(&v, source, 8); return static_cast<double>(v);}
  }
}

/// LZF 解压（移植自 liblzf 的 lzf_decompress，BSD 许可）。
/// 返回解压后的字节数，失败（数据损坏/缓冲区不够）返回 0。
std::size_t lzf_decompress(
  const std::uint8_t * in_data, std::size_t in_len,
  std::uint8_t * out_data, std::size_t out_len)
{
  const std::uint8_t * ip = in_data;
  const std::uint8_t * const in_end = in_data + in_len;
  std::uint8_t * op = out_data;
  std::uint8_t * const out_end = out_data + out_len;

  while (ip < in_end) {
    const unsigned int ctrl = *ip++;

    if (ctrl < (1U << 5)) {  // 直串：原样复制 ctrl + 1 个字节
      const std::size_t run = ctrl + 1U;
      if (ip + run > in_end || op + run > out_end) {
        return 0;
      }
      std::memcpy(op, ip, run);
      ip += run;
      op += run;
      continue;
    }

    // 回指：长度 = (ctrl >> 5) + 2（高 3 位为 7 时再补一个字节），
    //       距离 = ((ctrl & 0x1f) << 8) + 1 + 下一个字节
    std::size_t length = ctrl >> 5;
    if (ip >= in_end) {
      return 0;
    }
    if (length == 7U) {
      length += *ip++;
      if (ip >= in_end) {
        return 0;
      }
    }
    const std::size_t distance = ((ctrl & 0x1FU) << 8) + 1U + *ip++;
    length += 2U;

    if (static_cast<std::size_t>(op - out_data) < distance || op + length > out_end) {
      return 0;
    }
    const std::uint8_t * ref = op - distance;
    for (std::size_t i = 0; i < length; ++i) {  // 逐字节复制：允许重叠
      *op++ = *ref++;
    }
  }
  return static_cast<std::size_t>(op - out_data);
}

int find_field(const std::vector<FieldSpec> & fields, const std::vector<std::string> & names)
{
  for (std::size_t i = 0; i < fields.size(); ++i) {
    for (const auto & name : names) {
      if (fields[i].name == name) {
        return static_cast<int>(i);
      }
    }
  }
  return -1;
}

}  // namespace

bool read_pcd_file(
  const std::string & filename,
  Eigen::Matrix3Xd * vertices,
  Eigen::Matrix3Xd * normals,
  Eigen::Matrix3Xd * colors,
  std::string * error)
{
  std::string local_error;
  std::string * err = error != nullptr ? error : &local_error;
  vertices->resize(3, 0);
  if (normals != nullptr) {
    normals->resize(3, 0);
  }
  if (colors != nullptr) {
    colors->resize(3, 0);
  }

  std::ifstream input(filename, std::ios::binary);
  if (!input.is_open()) {
    *err = "无法打开 PCD 文件：" + filename;
    return false;
  }

  PcdHeader header;
  if (!parse_header(input, &header, err)) {
    return false;
  }

  const int ix = find_field(header.fields, {"x"});
  const int iy = find_field(header.fields, {"y"});
  const int iz = find_field(header.fields, {"z"});
  if (ix < 0 || iy < 0 || iz < 0) {
    *err = "PCD 缺少 x / y / z 字段：" + filename;
    return false;
  }
  for (const int index : {ix, iy, iz}) {
    const FieldSpec & field = header.fields[static_cast<std::size_t>(index)];
    if (field.type != 'F' || (field.size != 4 && field.size != 8) || field.count != 1) {
      *err = "PCD 的 " + field.name + " 字段必须是单分量 FLOAT32 / FLOAT64";
      return false;
    }
  }

  const int inx = find_field(header.fields, {"normal_x", "nx"});
  const int iny = find_field(header.fields, {"normal_y", "ny"});
  const int inz = find_field(header.fields, {"normal_z", "nz"});
  const bool has_normals = normals != nullptr && inx >= 0 && iny >= 0 && inz >= 0;

  int icolor = colors != nullptr ? find_field(header.fields, {"rgb", "rgba"}) : -1;
  if (icolor >= 0 && (header.fields[static_cast<std::size_t>(icolor)].size != 4 ||
    header.fields[static_cast<std::size_t>(icolor)].count != 1))
  {
    icolor = -1;  // 打包颜色的字节数不对，当作没有颜色
  }
  const int ired = find_field(header.fields, {"r"});
  const int igreen = find_field(header.fields, {"g"});
  const int iblue = find_field(header.fields, {"b"});
  const bool has_split_colors =
    colors != nullptr && icolor < 0 && ired >= 0 && igreen >= 0 && iblue >= 0;
  const bool has_colors = icolor >= 0 || has_split_colors;

  const std::size_t points = header.points;
  const std::size_t point_step = header.point_step;
  const unsigned long long record_bytes =
    static_cast<unsigned long long>(points) * static_cast<unsigned long long>(point_step);
  if (record_bytes > kMaxRecordBytes) {
    *err = "PCD 数据过大（" + std::to_string(record_bytes / (1024ULL * 1024ULL)) +
      " MB），超过单文件上限";
    return false;
  }
  std::vector<std::uint8_t> records(static_cast<std::size_t>(record_bytes));

  if (header.data == "ascii") {
    std::string payload(
      (std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    std::istringstream tokens(payload);
    std::string token;
    for (std::size_t p = 0; p < points; ++p) {
      std::uint8_t * record = records.data() + p * point_step;
      for (const auto & field : header.fields) {
        for (int c = 0; c < field.count; ++c) {
          if (!(tokens >> token)) {
            *err = "PCD 数据行数不足：期望 " + std::to_string(points) + " 个点，读到第 " +
              std::to_string(p + 1) + " 个点时数据就结束了";
            return false;
          }
          if (!store_ascii_value(
              field, token, record + field.offset + static_cast<std::size_t>(c) * field.size, err))
          {
            return false;
          }
        }
      }
    }
  } else if (header.data == "binary") {
    const std::size_t expected = points * point_step;
    input.read(reinterpret_cast<char *>(records.data()), static_cast<std::streamsize>(expected));
    if (static_cast<std::size_t>(input.gcount()) != expected) {
      *err = "PCD 二进制数据长度不足：期望 " + std::to_string(expected) + " 字节，实际 " +
        std::to_string(input.gcount()) + " 字节";
      return false;
    }
  } else {  // binary_compressed
    std::uint32_t compressed_size = 0;
    std::uint32_t uncompressed_size = 0;
    input.read(reinterpret_cast<char *>(&compressed_size), sizeof(compressed_size));
    if (static_cast<std::size_t>(input.gcount()) != sizeof(compressed_size)) {
      *err = "PCD 压缩数据头不完整（文件可能被截断）";
      return false;
    }
    input.read(reinterpret_cast<char *>(&uncompressed_size), sizeof(uncompressed_size));
    if (static_cast<std::size_t>(input.gcount()) != sizeof(uncompressed_size) ||
      compressed_size == 0 || uncompressed_size == 0)
    {
      *err = "PCD 压缩数据头不完整（文件可能被截断）";
      return false;
    }
    if (uncompressed_size != points * point_step) {
      *err = "PCD 压缩数据的解压长度与 POINTS * point_step 不一致";
      return false;
    }
    std::vector<std::uint8_t> compressed(compressed_size);
    input.read(
      reinterpret_cast<char *>(compressed.data()), static_cast<std::streamsize>(compressed_size));
    if (static_cast<std::size_t>(input.gcount()) != compressed_size) {
      *err = "PCD 压缩数据长度不足";
      return false;
    }
    std::vector<std::uint8_t> decompressed(uncompressed_size);
    if (lzf_decompress(
        compressed.data(), compressed.size(), decompressed.data(), decompressed.size()) !=
      uncompressed_size)
    {
      *err = "PCD 的 LZF 解压失败（数据损坏或不是 binary_compressed）";
      return false;
    }
    // 压缩布局是按字段分块的：先排所有点的 x，再排所有点的 y，……
    std::size_t field_offset = 0;
    for (const auto & field : header.fields) {
      const std::size_t field_bytes = field.bytes();
      for (std::size_t p = 0; p < points; ++p) {
        std::memcpy(
          records.data() + p * point_step + field.offset,
          decompressed.data() + field_offset + p * field_bytes, field_bytes);
      }
      field_offset += field_bytes * points;
    }
  }

  const auto point_capacity = static_cast<Eigen::Index>(points);
  Eigen::Matrix3Xd points_matrix(3, point_capacity);
  Eigen::Matrix3Xd normals_matrix(3, has_normals ? point_capacity : 0);
  Eigen::Matrix3Xd colors_matrix(3, has_colors ? point_capacity : 0);
  Eigen::Index valid = 0;

  for (std::size_t p = 0; p < points; ++p) {
    const std::uint8_t * record = records.data() + p * point_step;
    const double x = read_scalar(record, header.fields[static_cast<std::size_t>(ix)]);
    const double y = read_scalar(record, header.fields[static_cast<std::size_t>(iy)]);
    const double z = read_scalar(record, header.fields[static_cast<std::size_t>(iz)]);
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      continue;  // PCD 里常用 nan 表示无效点
    }
    points_matrix.col(valid) << x, y, z;

    if (has_normals) {
      const double nx = read_scalar(record, header.fields[static_cast<std::size_t>(inx)]);
      const double ny = read_scalar(record, header.fields[static_cast<std::size_t>(iny)]);
      const double nz = read_scalar(record, header.fields[static_cast<std::size_t>(inz)]);
      const bool finite_normals = std::isfinite(nx) && std::isfinite(ny) && std::isfinite(nz);
      normals_matrix.col(valid) << (finite_normals ? nx : 0.0), (finite_normals ? ny : 0.0),
        (finite_normals ? nz : 0.0);
    }

    if (icolor >= 0) {
      std::uint32_t packed = 0;
      std::memcpy(&packed, record + header.fields[static_cast<std::size_t>(icolor)].offset, 4);
      colors_matrix.col(valid) << static_cast<double>((packed >> 16) & 0xFFU),
        static_cast<double>((packed >> 8) & 0xFFU), static_cast<double>(packed & 0xFFU);
    } else if (has_split_colors) {
      colors_matrix.col(valid) << read_scalar(record, header.fields[static_cast<std::size_t>(ired)]),
        read_scalar(record, header.fields[static_cast<std::size_t>(igreen)]),
        read_scalar(record, header.fields[static_cast<std::size_t>(iblue)]);
    }
    ++valid;
  }

  if (valid < 3) {
    *err = "PCD 中有效点不足 3 个：" + filename;
    return false;
  }

  points_matrix.conservativeResize(3, valid);
  vertices->swap(points_matrix);
  if (has_normals) {
    normals_matrix.conservativeResize(3, valid);
    normals->swap(normals_matrix);
  }
  if (has_colors) {
    colors_matrix.conservativeResize(3, valid);
    colors->swap(colors_matrix);
  }
  return true;
}

bool write_pcd_file(
  const std::string & filename,
  const Eigen::Matrix3Xd & vertices,
  const Eigen::Matrix3Xd & normals,
  const Eigen::Matrix3Xd & colors,
  std::string * error)
{
  const Eigen::Index point_count = vertices.cols();
  if (point_count <= 0) {
    if (error != nullptr) {
      *error = "点云为空，不写出 PCD：" + filename;
    }
    return false;
  }
  const bool with_normals = normals.cols() == point_count;
  const bool with_colors = colors.cols() == point_count;

  const std::size_t normal_offset = 12;
  const std::size_t color_offset = with_normals ? 24 : 12;
  const std::size_t point_step = with_colors ? color_offset + 4 : color_offset;

  std::ostringstream header;
  header << "# .PCD v0.7 - Point Cloud Data file format\n"
         << "VERSION 0.7\n"
         << "FIELDS x y z";
  if (with_normals) {
    header << " normal_x normal_y normal_z";
  }
  if (with_colors) {
    header << " rgb";
  }
  header << "\nSIZE";
  header << " 4 4 4";
  for (std::size_t i = 0; i < (with_normals ? 3U : 0U) + (with_colors ? 1U : 0U); ++i) {
    header << " 4";
  }
  header << "\nTYPE";
  header << " F F F";
  for (std::size_t i = 0; i < (with_normals ? 3U : 0U) + (with_colors ? 1U : 0U); ++i) {
    header << " F";
  }
  header << "\nCOUNT";
  header << " 1 1 1";
  for (std::size_t i = 0; i < (with_normals ? 3U : 0U) + (with_colors ? 1U : 0U); ++i) {
    header << " 1";
  }
  header << "\nWIDTH " << point_count << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS "
         << point_count << "\nDATA binary\n";

  std::vector<std::uint8_t> buffer(static_cast<std::size_t>(point_count) * point_step);
  for (Eigen::Index i = 0; i < point_count; ++i) {
    std::uint8_t * record = buffer.data() + static_cast<std::size_t>(i) * point_step;
    const float x = static_cast<float>(vertices(0, i));
    const float y = static_cast<float>(vertices(1, i));
    const float z = static_cast<float>(vertices(2, i));
    std::memcpy(record + 0, &x, sizeof(float));
    std::memcpy(record + 4, &y, sizeof(float));
    std::memcpy(record + 8, &z, sizeof(float));
    if (with_normals) {
      const float nx = static_cast<float>(normals(0, i));
      const float ny = static_cast<float>(normals(1, i));
      const float nz = static_cast<float>(normals(2, i));
      std::memcpy(record + normal_offset + 0, &nx, sizeof(float));
      std::memcpy(record + normal_offset + 4, &ny, sizeof(float));
      std::memcpy(record + normal_offset + 8, &nz, sizeof(float));
    }
    if (with_colors) {
      const auto clamp = [](double value) {
          return static_cast<std::uint32_t>(std::lround(std::min(255.0, std::max(0.0, value))));
        };
      const std::uint32_t packed =
        (clamp(colors(0, i)) << 16) | (clamp(colors(1, i)) << 8) | clamp(colors(2, i));
      const float rgb_bits = [packed]() {
          float value = 0.0F;
          std::memcpy(&value, &packed, sizeof(float));
          return value;
        }();
      std::memcpy(record + color_offset, &rgb_bits, sizeof(float));
    }
  }

  std::ofstream output(filename, std::ios::binary);
  if (!output.is_open()) {
    if (error != nullptr) {
      *error = "无法写入 PCD 文件：" + filename;
    }
    return false;
  }
  const std::string header_text = header.str();
  output.write(header_text.data(), static_cast<std::streamsize>(header_text.size()));
  output.write(
    reinterpret_cast<const char *>(buffer.data()), static_cast<std::streamsize>(buffer.size()));
  if (!output.good()) {
    if (error != nullptr) {
      *error = "写入 PCD 文件失败：" + filename;
    }
    return false;
  }
  return true;
}

}  // namespace fast_robust_icp
