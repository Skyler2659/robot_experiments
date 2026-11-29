"""Run Codex through its RPC approval protocol and retain each decision."""

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time


def main():
    options = sys.argv[1:]
    automatic = bool(options and options[0] == "--auto-approve")
    if automatic:
        options = options[1:]
    reviews, codex, operation, *argv = options
    if operation != "exec":
        raise ValueError("Expected a fresh Codex episode")
    flags = argparse.ArgumentParser()
    flags.add_argument("-m", required=True)
    flags.add_argument("-c", action="append", default=[])
    flags.add_argument("--disable", action="append", default=[])
    flags.add_argument("--enable", action="append", default=[])
    flags.add_argument("-s", default="workspace-write")
    flags.add_argument("-C", required=True)
    flags.add_argument("-o", required=True)
    flags.add_argument("-i", action="append", default=[])
    flags.add_argument("--skip-git-repo-check", action="store_true")
    flags.add_argument("--json", action="store_true")
    flags.add_argument("prompt")
    args = flags.parse_args(argv)
    command = [codex, "app-server", "--listen", "stdio://"]
    for option, values in (("-c", args.c), ("--disable", args.disable), ("--enable", args.enable)):
        for value in values:
            command.extend([option, value])

    prompt = sys.stdin.read() if args.prompt == "-" else args.prompt
    review_dir = Path(reviews)
    serial = 0
    last_text = ""

    def output(value):
        print(json.dumps(value, ensure_ascii=False), flush=True)

    def send(value):
        child.stdin.write(json.dumps(value) + "\n")
        child.stdin.flush()

    def request(request_id, method, params):
        send({"jsonrpc": "2.0", "id": request_id, "method": method, "params": params})
        while True:
            message = receive()
            if message.get("id") == request_id and "method" not in message:
                if "error" in message:
                    raise RuntimeError(f"{method}: {message['error'].get('message')}")
                return message["result"]
            handle(message)

    def receive():
        line = child.stdout.readline()
        if not line:
            raise RuntimeError(f"Codex app server disconnected (exit {child.poll()})")
        return json.loads(line)

    def handle(message):
        nonlocal serial, last_text
        method = message.get("method")
        params = message.get("params", {})
        if "id" in message and method:
            if method != "mcpServer/elicitation/request" or params.get("serverName") != "pyrualean":
                send({"jsonrpc": "2.0", "id": message["id"], "error": {
                    "code": -32000, "message": "This episode only handles approvals for its robot tool server."
                }})
                return
            serial += 1
            path = review_dir / f"tool-{serial:04}.json"
            pending = path.with_suffix(".pending")
            pending.write_text(json.dumps(params, indent=2, ensure_ascii=False))
            os.replace(pending, path)
            answer = path.with_suffix(".decision.json")
            if automatic:
                meta = params.get("_meta") or {}
                known_tool = (meta.get("codex_approval_kind") == "mcp_tool_call"
                              and meta.get("tool_name") in {"python", "run_program", "finish"})
                result = {"action": "accept" if known_tool else "decline"}
                pending.write_text(json.dumps(result) + "\n")
                os.replace(pending, answer)
            else:
                deadline = time.monotonic() + 1800
                while not answer.is_file() and time.monotonic() < deadline and child.poll() is None:
                    time.sleep(.25)
                result = json.loads(answer.read_text()) if answer.is_file() else {"action": "decline"}
            if result.get("action") not in {"accept", "decline", "cancel"}:
                result = {"action": "decline"}
            send({"jsonrpc": "2.0", "id": message["id"], "result": result})
        elif method == "item/completed":
            item = dict(params.get("item", {}))
            if item.get("type") == "agentMessage":
                item["type"] = "agent_message"
                last_text = item.get("text", last_text)
            elif item.get("type") == "mcpToolCall":
                item["type"] = "mcp_tool_call"
            output({"type": "item.completed", "item": item})
        elif method == "thread/tokenUsage/updated":
            usage = params.get("tokenUsage", {}).get("total", {})
            output({"type": "turn.completed", "usage": {
                "input_tokens": usage.get("inputTokens", 0),
                "cached_input_tokens": usage.get("cachedInputTokens", 0),
                "output_tokens": usage.get("outputTokens", 0),
                "reasoning_output_tokens": usage.get("reasoningOutputTokens", 0),
            }})
        elif method == "error":
            output({"type": "error", "message": str(params.get("error", params))})

    with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as child:
        try:
            request(1, "initialize", {"clientInfo": {
                "name": "pyrualean-human-review", "version": "1.0"
            }, "capabilities": {"experimentalApi": True}})
            send({"jsonrpc": "2.0", "method": "initialized"})
            thread = request(2, "thread/start", {
                "cwd": args.C,
                "model": args.m,
                "sandbox": args.s,
                "approvalsReviewer": "user",
                "approvalPolicy": {"granular": {
                    "mcp_elicitations": True, "rules": False, "sandbox_approval": False,
                }},
            })["thread"]
            output({"type": "thread.started", "thread_id": thread["id"]})
            turn = request(3, "turn/start", {
                "threadId": thread["id"], "input": [
                    {"type": "text", "text": prompt},
                    *({"type": "localImage", "path": str(Path(p).resolve())} for p in args.i),
                ],
            })["turn"]
            while True:
                message = receive()
                handle(message)
                if message.get("method") != "turn/completed":
                    continue
                finished = message["params"]["turn"]
                if finished["id"] == turn["id"]:
                    Path(args.o).write_text(last_text)
                    return 0 if finished["status"] == "completed" else 1
        finally:
            child.terminate()


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as exc:
        print(json.dumps({"type": "error", "message": str(exc)}), flush=True)
        raise
