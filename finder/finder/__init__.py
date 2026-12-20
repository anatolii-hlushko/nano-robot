"""finder: find any object in a photo or camera frame, by text description and/or reference photos.

Backends (use any mix):
  yolo       YOLO-World open-vocabulary detector, runs locally (needs `ultralytics`)
  reference  feature matching against reference photos of the object (OpenCV only)
  llm        any vision LLM behind an OpenAI-compatible API (LM Studio, Ollama, OpenAI, ...)

Use it from Python (`Finder`), the command line (`python -m finder.cli`) or any MCP client
(`python -m finder.mcp_server`).
"""
from .core import Finder, FindResult, Detection  # noqa: F401

__version__ = "0.1.0"
