"""解析 sensor_msgs/CompressedImage 的 CDR 字节。

只关心两件事：header.stamp（用来和点云对齐）和原始压缩字节
（直接落盘成 .jpg，不做解码，避免二次有损编码）。
"""

_ENCAPSULATION = b'\x00\x01\x00\x00'
_JPEG_SOI = b'\xff\xd8\xff'
_JPEG_EOI = b'\xff\xd9'
_SEARCH_WINDOW = 512


def parse_compressed_image(blob):
    """返回 ``(header_stamp_ns, jpeg_bytes)``，失败时抛 ``ValueError``。"""
    if len(blob) < 16 or not blob.startswith(_ENCAPSULATION):
        raise ValueError('不是 CDR 封装（0x00 0x01）的 CompressedImage 消息')

    # builtin_interfaces/Time: int32 sec + uint32 nanosec，紧跟在 4 字节封装头之后。
    seconds = int.from_bytes(blob[4:8], 'little', signed=True)
    nanoseconds = int.from_bytes(blob[8:12], 'little')
    stamp_ns = seconds * 1_000_000_000 + nanoseconds

    start = blob.find(_JPEG_SOI, 12, _SEARCH_WINDOW)
    if start < 0:
        raise ValueError('消息里找不到 JPEG 起始标记，只支持 format=jpeg 的压缩图像')
    end = blob.rfind(_JPEG_EOI)
    if end < start:
        raise ValueError('JPEG 数据不完整，找不到结束标记')
    return stamp_ns, blob[start:end + 2]
