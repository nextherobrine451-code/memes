# Author: Adam Oubtrou
import json, shutil, sys
from pathlib import Path

src = Path(__file__).resolve().parent
dst = Path(sys.argv[1] if len(sys.argv) > 1 else src.parent / (src.name + "_shareable"))
shutil.copytree(src, dst, ignore=shutil.ignore_patterns("secrets.h", "__pycache__", "*.csv", "counts", "belt_config*.json"))
shutil.copy(src / "secrets.h.example", dst / "secrets.h")
p = dst / "gui_config.json"
if p.exists():
    c = json.loads(p.read_text())
    c["password"] = ""; c["esp_a"] = c["esp_b"] = ""; c["send_enabled"] = False
    c["cameras"] = {k: "" for k in c.get("cameras", {})}
    p.write_text(json.dumps(c, indent=2))
print("shareable copy written to", dst)
