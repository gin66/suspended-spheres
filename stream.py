import json, sys

for line in sys.stdin:
    try:
        j = json.loads(line)
        e = j.get("assistantMessageEvent", {})
        if e.get("type") in ("thinking_delta", "text_delta"):
            print(e.get("delta", ""), end="", flush=True)
    except:
        pass

print()
