#!/usr/bin/env python3
"""Tests for bp_pin_check.py; run by the bluepilot-hooks job: python3 -m unittest discover -s .github -p 'test_bp_*.py'"""
import contextlib
import importlib
import io
import subprocess
import sys
import tempfile
import unittest
import urllib.error
from email.message import Message
from pathlib import Path
from unittest import mock

with mock.patch.object(sys, "path", [str(Path(__file__).resolve().parent), *sys.path]):
  pin_check = importlib.import_module("bp_pin_check")

PIN = "1234567890abcdef1234567890abcdef12345678"


def compare(status):
  return mock.patch.object(pin_check, "api", return_value={"status": status})


class TestOnBranch(unittest.TestCase):
  def test_behind_passes(self):
    with compare("behind") as api:
      self.assertIsNone(pin_check.check("library", PIN, "BluePilotDev/bluepilot-lateral", "main"))
    api.assert_called_once_with(f"repos/BluePilotDev/bluepilot-lateral/compare/main...{PIN}")

  def test_identical_passes(self):
    with compare("identical"):
      self.assertIsNone(pin_check.check("library", PIN, "BluePilotDev/bluepilot-lateral", "main"))

  def test_ahead_or_diverged_fails_naming_pin_branch_status_and_fix(self):
    for status in ("ahead", "diverged"):
      with compare(status):
        message = pin_check.check("library", PIN, "BluePilotDev/bluepilot-lateral", "main")
      self.assertEqual(message, f"library pin 123456789 is not on BluePilotDev/bluepilot-lateral main (compare status: {status}): " +
                                "merge the car code / library PR first, then move the pin to its merge commit")


class TestNoAnswer(unittest.TestCase):
  def test_api_failure_or_unexpected_json_fails(self):
    errors = (urllib.error.HTTPError("u", 404, "Not Found", Message(), None), urllib.error.URLError("no route"), TimeoutError())
    for side_effect in (*errors, [{}], [[]], [{"status": None}]):
      with mock.patch.object(pin_check, "api", side_effect=side_effect):
        message = pin_check.check("library", PIN, "BluePilotDev/bluepilot-lateral", "main")
      self.assertRegex(str(message), r"^library pin 123456789 is not on BluePilotDev/bluepilot-lateral main \(compare status: .+\): merge")


class TestMain(unittest.TestCase):
  """main() reads the library gitlink from a commit's tree, so the submodule never has to be checked out."""
  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)

    def git(*args):
      subprocess.run(["git", "-C", tmp.name, "-c", "commit.gpgsign=false", *args], check=True, capture_output=True)
    git("init", "-q")
    git("update-index", "--add", "--cacheinfo", f"160000,{PIN},opendbc/bluepilot_lateral")
    git("-c", "user.name=t", "-c", "user.email=t@t", "commit", "-q", "-m", "pin")
    self.cwd = tmp.name

  def run_main(self, status):
    out = io.StringIO()
    with compare(status) as api, contextlib.redirect_stdout(out), contextlib.chdir(self.cwd):
      code = pin_check.main([])
    api.assert_called_once_with(f"repos/BluePilotDev/bluepilot-lateral/compare/main...{PIN}")
    return code, out.getvalue()

  def test_pin_on_main_passes(self):
    code, out = self.run_main("behind")
    self.assertEqual(code, 0)
    self.assertEqual(out, "ok: library pin 123456789 is on BluePilotDev/bluepilot-lateral main\n")

  def test_pin_off_main_fails_with_an_annotation(self):
    code, out = self.run_main("ahead")
    self.assertEqual(code, 1)
    self.assertEqual(out, "::error file=opendbc/bluepilot_lateral::library pin 123456789 is not on BluePilotDev/bluepilot-lateral main " +
                          "(compare status: ahead): merge the car code / library PR first, then move the pin to its merge commit\n")


if __name__ == "__main__":
  unittest.main()
