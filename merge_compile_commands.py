"""合并多个 compile_commands.json 文件，可选去重"""
import json
import sys
import glob
import os

def merge_compile_commands(pattern, output, deduplicate=False):
    merged = []
    for filepath in glob.glob(pattern, recursive=True):
        if os.path.abspath(filepath) == os.path.abspath(output):
            continue  # 跳过输出文件自身
        with open(filepath, 'r') as f:
            try:
                data = json.load(f)
                if isinstance(data, list):
                    merged.extend(data)
                else:
                    print(f"警告: {filepath} 不是 JSON 数组，已跳过", file=sys.stderr)
            except json.JSONDecodeError:
                print(f"警告: {filepath} 不是合法 JSON，已跳过", file=sys.stderr)

    if deduplicate:
        # 将每个条目转为排序后的 JSON 字符串以去重
        seen = set()
        unique = []
        for entry in merged:
            key = json.dumps(entry, sort_keys=True)
            if key not in seen:
                seen.add(key)
                unique.append(entry)
        merged = unique

    with open(output, 'w') as f:
        json.dump(merged, f, indent=2)

    print(f"已合并 {len(merged)} 条编译命令到 {output}")

if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description="合并 compile_commands.json")
    parser.add_argument("pattern", help="glob 模式，如 'build/**/compile_commands.json'")
    parser.add_argument("-o", "--output", default="compile_commands.json", help="输出文件")
    parser.add_argument("--dedup", action="store_true", help="去重")
    args = parser.parse_args()
    merge_compile_commands(args.pattern, args.output, args.dedup)
