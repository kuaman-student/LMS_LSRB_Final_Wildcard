import re
from pathlib import Path

# --- Configuration ---
ROOT_DIR = Path("./")   # Path containing your folders
OUTPUT_FILE = Path("monolith_for_ai.txt")  # Output file name
EXTENSIONS = {".h", ".ino"}

# Regex matches: single-line comments, multi-line comments, char literals, string literals
COMMENT_PATTERN = re.compile(
    r'//.*?$|/\*.*?\*/|\'(?:\\.|[^\\\'])*\'|"(?:\\.|[^\\"])*"',
    re.DOTALL | re.MULTILINE
)


def strip_comments(code: str) -> str:
    """Remove C/C++ comments while preserving string and character literals."""
    def replacer(match: re.Match) -> str:
        text = match.group(0)
        if text.startswith("/*"):
            return " "  # Prevent merging adjacent tokens (e.g., int/*c*/x -> int x)
        if text.startswith("//"):
            return ""
        return text  # Keep string/char literals intact

    cleaned = COMMENT_PATTERN.sub(replacer, code)
    lines = [line.rstrip() for line in cleaned.splitlines()]
    cleaned = "\n".join(lines)
    # Collapse 3+ blank lines into 1 blank line to save AI context tokens
    cleaned = re.sub(r"\n{3,}", "\n\n", cleaned)
    return cleaned.strip()


def build_monolith(root_dir: Path, output_file: Path) -> None:
    
    # Collect matching files and sort: by folder, then .h before .ino, then filename
    files = [
        p for p in root_dir.rglob("*")
        if p.is_file() and p.suffix.lower() in EXTENSIONS
    ]
    files.sort(key=lambda p: (str(p.parent), 0 if p.suffix.lower() == ".h" else 1, p.name))

    if not files:
        print("No .h or .ino files found.")
        return

    sections = []
    # Add a compact file index at the top so the AI immediately sees the project structure
    index_lines = ["PROJECT FILE INDEX:"] + [
        f"- {f.relative_to(root_dir).as_posix()}" for f in files
    ]
    sections.append("\n".join(index_lines))

    for file_path in files:
        rel_path = file_path.relative_to(root_dir).as_posix()
        raw_code = file_path.read_text(encoding="utf-8", errors="replace")
        cleaned_code = strip_comments(raw_code)

        section = (
            f"{'=' * 60}\n"
            f"FILE: {rel_path}\n"
            f"{'=' * 60}\n"
            f"{cleaned_code}"
        )
        sections.append(section)

    output_file.write_text("\n\n".join(sections) + "\n", encoding="utf-8")
    print(f"Combined {len(files)} files into {output_file.resolve()}")


if __name__ == "__main__":
    build_monolith(ROOT_DIR, OUTPUT_FILE)