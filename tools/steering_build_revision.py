import subprocess

Import("env")  # noqa: F821

revision = subprocess.check_output(
    ["git", "rev-parse", "--short=8", "HEAD"], cwd=env["PROJECT_DIR"], text=True,
).strip()
env.Append(CPPDEFINES=[("SALUS_STEERING_REVISION", f"0x{revision}u")])
