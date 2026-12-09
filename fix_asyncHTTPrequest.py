Import("env")
import glob
import os
import re

libdeps_dir = env.subst("$PROJECT_LIBDEPS_DIR")
matches = glob.glob(os.path.join(libdeps_dir, "**", "asyncHTTPrequest.cpp"), recursive=True)

for filepath in matches:
    with open(filepath, "r", encoding="utf-8") as f:
        content = f.read()

    updated = content

    # 1. Fix missing _release in parameterless send()
    updated = re.sub(
        r'(bool\s+asyncHTTPrequest::send\(\)\s*\{\s*DEBUG_HTTP\([^)]+\);\s*_seize;\s*if\s*\(\s*!\s*_buildRequest\(\)\s*\))\s*return\s+false;',
        r'\1 { _release; return false; }',
        updated,
        count=1
    )

    # 2. Fix missing _release in abort()
    updated = re.sub(
        r'(void\s+asyncHTTPrequest::abort\(\)\s*\{\s*DEBUG_HTTP\([^)]+\);\s*_seize;\s*if\s*\(\s*!\s*_client\s*\))\s*return;',
        r'\1 { _release; return; }',
        updated,
        count=1
    )

    # 3. Fix missing _release in _onData() when _collectHeaders() returns false
    updated = re.sub(
        r'(if\s*\(\s*_readyState\s*==\s*readyStateOpened\s*\)\s*\{\s*if\s*\(\s*!\s*_collectHeaders\(\)\s*\))\s*return;',
        r'\1 { _release; return; }',
        updated,
        count=1
    )

     # 4. Fix mismatched delete temp -> delete[] temp in _send()
    updated = re.sub(
        r'(uint8_t\*\s*temp\s*=\s*new\s+uint8_t\[100\];[\s\S]*?)delete\s+temp;',
        r'\1delete[] temp;',
        updated,
        count=1
    )

    if updated != content:
        with open(filepath, "w", encoding="utf-8") as f:
            f.write(updated)
        print(f"[PATCH] Fixed 3 missing _release mutex leaks in {filepath}")
    else:
        print(f"[PATCH] Already patched or no changes needed for {filepath}")
