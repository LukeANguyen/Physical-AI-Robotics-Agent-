"""Perception detectors (Color+Sobel, YOLOv8n, SmolVLM), task parser, and MCP agent loop."""

from edgeagent.perception.agent import AgentRunResult, EdgeAgentController
from edgeagent.perception.base import BaseDetector, Detection, DetectionResult, create_detector
from edgeagent.perception.color_edge_detector import ColorEdgeDetector, sobel_l1_magnitude
from edgeagent.perception.smolvlm_detector import SmolVLMDetector
from edgeagent.perception.task_parser import ParsedTask, parse_task
from edgeagent.perception.yolo_detector import YOLOv8nDetector

__all__ = [
    "AgentRunResult",
    "BaseDetector",
    "ColorEdgeDetector",
    "Detection",
    "DetectionResult",
    "EdgeAgentController",
    "ParsedTask",
    "SmolVLMDetector",
    "YOLOv8nDetector",
    "create_detector",
    "parse_task",
    "sobel_l1_magnitude",
]
