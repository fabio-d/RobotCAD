#!/usr/bin/env python3
"""Call one RobotCAD MCP tool from the shell and print the reply as a model's MCP client would see it.

Text content is printed as is (not JSON-escaped); images are saved as PNG files and their paths printed.

Usage:
  mcp_call.py TOOL [ARGS_JSON | @file.json]          arguments as JSON, or from a file
  mcp_call.py edit --script FILE.js                  run a script file with the `edit` tool (also query)
  mcp_call.py --list                                 list the tools
  mcp_call.py --instructions                         the server's instructions (what a client gets at initialize)

Options:
  --url URL        MCP endpoint (default http://127.0.0.1:8765/mcp, or $ROBOTCAD_MCP_URL)
  --images DIR     where images go (default: the current directory)
  --raw            print the JSON-RPC reply instead
Exit status: 0 for a reply, 1 when the tool reports an error, 2 for transport or usage errors.
"""
import argparse
import base64
import json
import os
import sys
import urllib.error
import urllib.request


def rpc(url, method, params):
    body = json.dumps({"jsonrpc": "2.0", "id": 1, "method": method, "params": params}).encode()
    req = urllib.request.Request(url, body, {"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=600) as r:
        return json.load(r)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("tool", nargs="?")
    ap.add_argument("args", nargs="?", help="arguments as JSON, or @file.json")
    ap.add_argument("--script", help="a script file, passed as the `script` argument")
    ap.add_argument("--list", action="store_true", help="list the tools")
    ap.add_argument("--instructions", action="store_true", help="print the server's instructions")
    ap.add_argument("--url", default=os.environ.get("ROBOTCAD_MCP_URL", "http://127.0.0.1:8765/mcp"))
    ap.add_argument("--images", default=".")
    ap.add_argument("--raw", action="store_true")
    a = ap.parse_args()

    try:
        if a.instructions:
            res = rpc(a.url, "initialize", {"protocolVersion": "2025-06-18", "capabilities": {},
                                            "clientInfo": {"name": "mcp_call", "version": "1"}})
            print(res.get("result", {}).get("instructions", json.dumps(res, indent=1)))
            return 0
        if a.list:
            res = rpc(a.url, "tools/list", {})
            if a.raw:
                print(json.dumps(res, indent=1))
            else:
                for t in res.get("result", {}).get("tools", []):
                    print(f"{t['name']}: {t.get('description', '').splitlines()[0] if t.get('description') else ''}")
            return 0
        if not a.tool:
            ap.error("name a tool, or use --list")
        args = {}
        if a.args:
            text = open(a.args[1:]).read() if a.args.startswith("@") else a.args
            args = json.loads(text)
        if a.script:
            args["script"] = open(a.script).read()
        res = rpc(a.url, "tools/call", {"name": a.tool, "arguments": args})
    except (urllib.error.URLError, OSError) as e:
        print(f"mcp_call: cannot reach {a.url}: {e}", file=sys.stderr)
        return 2
    except json.JSONDecodeError as e:
        print(f"mcp_call: arguments are not valid JSON: {e}", file=sys.stderr)
        return 2

    if a.raw:
        print(json.dumps(res, indent=1))
        return 0
    if "error" in res:
        print(json.dumps(res["error"], indent=1), file=sys.stderr)
        return 2
    result = res.get("result", {})
    os.makedirs(a.images, exist_ok=True)
    n = 0
    for c in result.get("content", []):
        if c.get("type") == "text":
            print(c["text"])
        elif c.get("type") == "image":
            n += 1
            ext = "png" if "png" in c.get("mimeType", "image/png") else "jpg"
            path = os.path.abspath(os.path.join(a.images, f"{a.tool}_{os.getpid()}_{n}.{ext}"))
            with open(path, "wb") as f:
                f.write(base64.b64decode(c["data"]))
            print(f"IMAGE {path}")
        else:
            print(json.dumps(c, indent=1))
    return 1 if result.get("isError") else 0


if __name__ == "__main__":
    sys.exit(main())
