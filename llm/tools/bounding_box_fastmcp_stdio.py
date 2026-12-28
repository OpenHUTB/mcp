"""stdio entry point used only by the real offline FastMCP Client test."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parents[1]))

from src.bounding_box_fastmcp_app import create_app


if __name__ == "__main__":
    if "--http" in sys.argv:
        port = int(sys.argv[sys.argv.index("--http") + 1])
        create_app().run(transport="streamable-http", host="127.0.0.1", port=port,
                         show_banner=False)
    else:
        create_app().run(transport="stdio", show_banner=False)
