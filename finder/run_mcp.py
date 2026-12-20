"""Starts the finder MCP server from any working directory (for MCP clients that cannot set one)."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from finder.mcp_server import main  # noqa: E402

main()
