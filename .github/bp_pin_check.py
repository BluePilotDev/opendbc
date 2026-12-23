#!/usr/bin/env python3
"""BluePilot: fail a PR whose library pointer isn't on the library's main (BluePilotDev/bluepilot#520).

A pin on an open PR branch can vanish when that branch is rebased or deleted, and it skips the library's own review
and checks. GitHub's compare API answers reachability without a clone: compare/<branch>...<pin> is `behind` or
`identical` when the pin is the branch tip or one of its ancestors. Anything else, or no answer, fails.
usage: bp_pin_check.py [<merge result ref>, default HEAD]   (env: GITHUB_TOKEN, optional)"""
import json
import os
import subprocess
import sys
import urllib.request

LIBRARY = ("opendbc/bluepilot_lateral", "BluePilotDev/bluepilot-lateral", "main")  # gitlink path, repo, branch
FIX = "merge the car code / library PR first, then move the pin to its merge commit"


def api(path: str):
  """GET https://api.github.com/<path> as parsed JSON; raises on a network error or a non-2xx answer."""
  token = os.environ.get("GITHUB_TOKEN")
  headers = {"Accept": "application/vnd.github+json", **({"Authorization": f"Bearer {token}"} if token else {})}
  with urllib.request.urlopen(urllib.request.Request(f"https://api.github.com/{path}", headers=headers), timeout=30) as r:
    return json.load(r)


def check(name: str, pin: str, repo: str, branch: str) -> str | None:
  """None when pin is reachable from repo's branch, else the failure message."""
  try:
    status = api(f"repos/{repo}/compare/{branch}...{pin}")["status"]
  except Exception as e:  # no answer, or not the answer compare gives: either way the pin isn't proven on the branch
    status = f"unknown: {e!r}"
  if status in ("behind", "identical"):
    return None
  return f"{name} pin {pin[:9]} is not on {repo} {branch} (compare status: {status}): {FIX}"


def gitlink(ref: str, path: str) -> str:
  """The commit a submodule points at in ref's tree (`160000 commit <sha>\t<path>`)."""
  return subprocess.run(["git", "ls-tree", ref, path], check=True, capture_output=True, text=True).stdout.split()[2]


def main(argv: list[str]) -> int:
  head = argv[0] if argv else "HEAD"
  path, repo, branch = LIBRARY
  pin = gitlink(head, path)
  if error := check("library", pin, repo, branch):
    print(f"::error file={path}::{error}")
    return 1
  print(f"ok: library pin {pin[:9]} is on {repo} {branch}")
  return 0


if __name__ == "__main__":
  sys.exit(main(sys.argv[1:]))
