"""一键将当前学习计划与全部 week* 核心源码打包为单份 Markdown（study_bundle.md）。

适用场景：
- 直接上传到手机端 Gemini App / 自定义 Gem 知识库，随时随地提问复习；
- 上传到 NotebookLM 生成中文语音播客、知识点提纲和自测题。

在项目根目录运行：
    python -B scripts/export_study_bundle.py
    python -B scripts/export_study_bundle.py --output study_bundle.md --no-tests
"""

import argparse
from datetime import datetime
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parent.parent


def collect_source_files(root: Path, include_tests: bool = True) -> list[Path]:
    """按模块顺序收集 planners 与各 week* 下全部非空 Python 源码文件。"""
    files: list[Path] = []
    source_dirs: list[Path] = []
    planners_dir = root / "planners"
    if planners_dir.is_dir():
        source_dirs.append(planners_dir)
    source_dirs.extend(
        sorted(p for p in root.iterdir() if p.is_dir() and p.name.startswith("week"))
    )
    for target_dir in source_dirs:
        for py_file in sorted(target_dir.rglob("*.py")):
            if {"__pycache__", ".cache", ".venv"}.intersection(py_file.relative_to(target_dir).parts):
                continue
            if py_file.name == "__init__.py" and py_file.stat().st_size == 0:
                continue
            if not include_tests and py_file.name.startswith("test_"):
                continue
            files.append(py_file)
    return files


def build_bundle(root: Path, include_tests: bool = True) -> str:
    """生成结构化的单文件学习上下文 Markdown。"""
    files = collect_source_files(root, include_tests=include_tests)
    generated_at = datetime.now().strftime("%Y-%m-%d %H:%M")

    sections: list[str] = [
        "# Path_planning_study — 移动端 AI 学习合集",
        "",
        f"> 生成时间：{generated_at} | 包含文件数：{len(files)} 个 Python 源码文件 + `PLAN.md`",
        "",
        "## 给 AI 导师的建议用法（复制到 Gem 指令或首轮提问）",
        "",
        "- 你是我的机器人路径规划学习导师，请基于这份文档中的学习计划和真实代码回答问题。",
        "- 解释算法时请结合具体函数名、变量名和几何约定（例如 `week01` 的 `(row, col)` 格心约定、`week02/benchmark_map.py` 的 AABB 净空）。",
        "- 我复习时，可以按「概念提问 → 代码逐行拆解 → 出 3 道易错选择题」的节奏带我巩固。",
        "",
        "## 目录结构",
        "",
        "```text",
        "PLAN.md",
        *(f.relative_to(root).as_posix() for f in files),
        "```",
        "",
    ]

    plan_file = root / "PLAN.md"
    if plan_file.exists():
        sections.extend(
            [
                "---",
                "",
                "## 文件：`PLAN.md`",
                "",
                plan_file.read_text(encoding="utf-8").strip(),
                "",
            ]
        )

    for py_file in files:
        rel = py_file.relative_to(root).as_posix()
        content = py_file.read_text(encoding="utf-8").rstrip()
        sections.extend(
            [
                "---",
                "",
                f"## 文件：`{rel}`",
                "",
                "```python",
                content,
                "```",
                "",
            ]
        )

    return "\n".join(sections)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output",
        type=Path,
        default=REPO_ROOT / "study_bundle.md",
        help="输出 Markdown 文件路径（默认：工作区根目录 study_bundle.md）。",
    )
    parser.add_argument(
        "--no-tests",
        action="store_true",
        help="仅包含算法实现源码，省略 test_*.py 单元测试文件。",
    )
    args = parser.parse_args()

    bundle_text = build_bundle(REPO_ROOT, include_tests=not args.no_tests)
    args.output.write_text(bundle_text, encoding="utf-8")
    size_kb = args.output.stat().st_size / 1024.0
    print(f"Generated {args.output} ({size_kb:.1f} KB)")


if __name__ == "__main__":
    main()
