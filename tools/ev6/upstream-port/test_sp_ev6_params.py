from pathlib import Path
import re
text = Path("openpilot/common/params_keys.h").read_text()
for key in ("CanfdHDA2", "HyundaiCameraSCC"):
    pattern = r'\{"' + key + r'",\s*\{PERSISTENT,\s*INT,\s*"1"\}\}'
    assert len(re.findall(pattern, text)) == 1, key
print("Both harness parameters are persisted with default 1")
