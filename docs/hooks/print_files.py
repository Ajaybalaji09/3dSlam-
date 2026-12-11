"""MkDocs hook: serve the STL files in print/ with the site, so the 3D-printed parts page can link to
them for download without keeping a second copy under docs/."""
from pathlib import Path

from mkdocs.structure.files import File


def on_files(files, config):
    root = Path(config.config_file_path).parent
    for stl in sorted((root / "print").glob("*.[sS][tT][lL]")):
        files.append(File.generated(config, f"print/{stl.name}", abs_src_path=str(stl)))
    return files
