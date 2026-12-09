Import("env")
import glob
import os

libdeps_dir = env.subst("$PROJECT_LIBDEPS_DIR")
matches = glob.glob(os.path.join(libdeps_dir, "**", "asyncHTTPrequest.cpp"), recursive=True)

for filepath in matches:
    with open(filepath, "r", encoding="utf-8") as f:
        content = f.read()

    updated = content

    # 1. Fix missing _release in parameterless send()
    old_send = """bool\tasyncHTTPrequest::send(){
    DEBUG_HTTP("send()\\r\\n");
    _seize;
    if( ! _buildRequest()) return false;"""

    new_send = """bool\tasyncHTTPrequest::send(){
    DEBUG_HTTP("send()\\r\\n");
    _seize;
    if( ! _buildRequest()) { _release; return false; }"""

    # Fallback if spaces were used instead of a tab after bool
    old_send_spaces = old_send.replace("bool\t", "bool    ")
    new_send_spaces = new_send.replace("bool\t", "bool    ")

    updated = updated.replace(old_send, new_send).replace(old_send_spaces, new_send_spaces)

    # 2. Fix missing _release in abort()
    old_abort = """    _seize;
    if(! _client) return;"""

    new_abort = """    _seize;
    if(! _client) { _release; return; }"""

    updated = updated.replace(old_abort, new_abort)

    if updated != content:
        with open(filepath, "w", encoding="utf-8") as f:
            f.write(updated)
        print(f"[PATCH] Fixed missing _release in {filepath}")
