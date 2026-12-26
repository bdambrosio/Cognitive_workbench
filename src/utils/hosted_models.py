"""The hosted models set up under measure/models/, by file name.

Used by the run-prompts tool and by the launcher's --model flag.
"""

from pathlib import Path
from typing import Any, Dict

import yaml

MODELS_DIR = Path(__file__).resolve().parents[2] / "measure" / "models"


def hosted_models() -> Dict[str, Dict[str, Any]]:
    """name -> llm_config for every hosted model file under measure/models/.
    A file is hosted when its llm_config names an api_key."""
    found = {}
    for path in sorted(MODELS_DIR.glob("*.yaml")):
        cfg = (yaml.safe_load(path.read_text()) or {}).get("llm_config") or {}
        if cfg.get("api_key"):
            found[path.stem] = cfg
    return found
