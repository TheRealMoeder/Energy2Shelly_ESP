Import("env")
import glob
import os
import re

libdeps_dir = env.subst("$PROJECT_LIBDEPS_DIR")

# 1. Patch asyncHTTPrequest.h to track whether Content-Length header was actually present
for h_file in glob.glob(os.path.join(libdeps_dir, "**", "asyncHTTPrequest.h"), recursive=True):
    with open(h_file, "r", encoding="utf-8") as f:
        content = f.read()

    if "_hasContentLength" not in content:
        updated = re.sub(
            r'(size_t\s+_contentLength;)',
            r'\1\n    bool\t_hasContentLength;',
            content,
            count=1
        )
        if updated != content:
            with open(h_file, "w", encoding="utf-8") as f:
                f.write(updated)
            print(f"[PATCH] Added _hasContentLength to {h_file}")

# 2. Patch asyncHTTPrequest.cpp
for cpp_file in glob.glob(os.path.join(libdeps_dir, "**", "asyncHTTPrequest.cpp"), recursive=True):
    with open(cpp_file, "r", encoding="utf-8") as f:
        content = f.read()

    updated = content

    # Fix A: Missing _release in parameterless send()
    updated = re.sub(
        r'(bool\s+asyncHTTPrequest::send\(\)\s*\{\s*DEBUG_HTTP\([^)]+\);\s*_seize;\s*if\s*\(\s*!\s*_buildRequest\(\)\s*\))\s*return\s+false;',
        r'\1 { _release; return false; }',
        updated,
        count=1
    )

    # Fix B: Missing _release in abort()
    updated = re.sub(
        r'(void\s+asyncHTTPrequest::abort\(\)\s*\{\s*DEBUG_HTTP\([^)]+\);\s*_seize;\s*if\s*\(\s*!\s*_client\s*\))\s*return;',
        r'\1 { _release; return; }',
        updated,
        count=1
    )

    # Fix C: Missing _release in _onData() when _collectHeaders() returns false
    updated = re.sub(
        r'(if\s*\(\s*_readyState\s*==\s*readyStateOpened\s*\)\s*\{\s*if\s*\(\s*!\s*_collectHeaders\(\)\s*\))\s*return;',
        r'\1 { _release; return; }',
        updated,
        count=1
    )

    # Fix D: Mismatched delete temp -> delete[] temp in _send()
    updated = re.sub(
        r'(uint8_t\*\s*temp\s*=\s*new\s+uint8_t\[100\];[\s\S]*?)delete\s+temp;',
        r'\1delete[] temp;',
        updated,
        count=1
    )

    # Fix E: Initialize _hasContentLength = false in constructor and _onConnect()
    updated = re.sub(
        r'(_contentLength\s*=\s*0;)',
        r'\1\n    _hasContentLength = false;',
        updated
    )

    # Fix F: Set _hasContentLength = true only when Content-Length header exists
    updated = re.sub(
        r'(header\s*\*hdr\s*=\s*_getHeader\("Content-Length"\);\s*if\s*\(\s*hdr\s*\)\s*\{)',
        r'\1\n        _hasContentLength = true;',
        updated,
        count=1
    )

    # Fix G: Only mark readyStateDone in _onData() if _hasContentLength is true (otherwise keep streaming!)
    updated = re.sub(
        r'if\s*\(\s*!\s*_chunked\s*&&\s*\(\s*_response->available\(\)\s*\+\s*_contentRead\s*\)\s*>=\s*_contentLength\s*\)',
        r'if( ! _chunked && _hasContentLength && (_response->available() + _contentRead) >= _contentLength)',
        updated,
        count=1
    )

    # Fix H: Preserve user-configured _timeout instead of overwriting _timeout = 0
    updated = re.sub(
        r'(\n\s*_timeout\s*=\s*0;)',
        r' // preserved user timeout',
        updated
    )

    if updated != content:
        with open(cpp_file, "w", encoding="utf-8") as f:
            f.write(updated)
        print(f"[PATCH] Applied stream, timeout & mutex fixes to {cpp_file}")
    else:
        print(f"[PATCH] Already patched or no changes needed for {cpp_file}")
