# Copyright (c) WheelLoong - All Rights Reserved.
#
# Unauthorized copying of this file, via any medium is strictly prohibited
# Proprietary and confidential
# Author: Min.Wu <wumin@openloong.net>, 2026/02/06


import os
import subprocess
import sys

script_dir = os.path.dirname(os.path.abspath(__file__))
package_root = os.path.dirname(script_dir)
os.chdir(package_root)


TARGET_CODES = [
    "include/utest_examples",
    "include/logger",
    "include/wheel_config",
    "src/logger",
    "src/utest_examples",
    "src/wheel_config",
]


def run_ament_uncrustify():
    """Run uncrustify formatting checks."""
    full_cmd = ["ament_uncrustify"] + TARGET_CODES
    print("-" * 30)
    print("Running command: " + " ".join(full_cmd))

    try:
        process = subprocess.run(full_cmd, capture_output=True, text=True)
        if process.returncode == 0:
            print("[ament_uncrustify]: No issues found. Done!")
            return True
        else:
            print(process.stdout.strip())
            if process.stderr:
                print(process.stderr.strip())
            return False
    except Exception as e:
        print(f"Error running ament_uncrustify: {e}")
        return False


def run_ament_cpplint():
    """Run cpplint style checks."""
    full_cmd = ["ament_cpplint"] + TARGET_CODES
    print("-" * 30)
    print("Running command: " + " ".join(full_cmd))

    try:
        process = subprocess.run(full_cmd, capture_output=True, text=True)
        if process.returncode == 0:
            print("[ament_cpplint]: No issues found. Done!")
            return True
        else:
            print(process.stdout.strip())
            if process.stderr:
                print(process.stderr.strip())
            return False
    except Exception as e:
        print(f"Error running ament_cpplint: {e}")
        return False


def run_ament_cppcheck():
    """Run cppcheck for potential defects."""
    full_cmd = ["ament_cppcheck", "--language", "c++"] + TARGET_CODES
    print("-" * 30)
    print("Running command: " + " ".join(full_cmd))

    try:
        process = subprocess.run(full_cmd, capture_output=True, text=True)
        if process.returncode == 0:
            print("[ament_cppcheck]: No issues found. Done!")
            return True
        else:
            print(process.stdout.strip())
            if process.stderr:
                print(process.stderr.strip())
            return False
    except Exception as e:
        print(f"Error running ament_cppcheck: {e}")
        return False


def run_lint_cmake():
    """Run lint check for CMakeLists.txt."""
    full_cmd = [
        "ament_lint_cmake",
        os.path.join(package_root, "CMakeLists.txt"),
    ]
    print("-" * 30)
    print("Running command: " + " ".join(full_cmd))

    try:
        process = subprocess.run(full_cmd, capture_output=True, text=True)
        if process.returncode == 0:
            print("[ament_lint_cmake]: No issues found. Done!")
            return True
        else:
            print(process.stdout.strip())
            if process.stderr:
                print(process.stderr.strip())
            return False
    except Exception as e:
        print(f"Error running ament_lint_cmake: {e}")
        return False


def run_all_checks():
    is_uncrustify_done = run_ament_uncrustify()
    is_cpplint_done = run_ament_cpplint()
    is_cppcheck_done = run_ament_cppcheck()
    is_lint_cmake_done = run_lint_cmake()
    if all([
        is_uncrustify_done,
        is_cpplint_done,
        is_cppcheck_done,
        is_lint_cmake_done,
    ]):
        print("[Summary] All linting checks passed successfully!")
        sys.exit(0)
    else:
        print("[Summary] Checks failed. Please review the above messages.")
        sys.exit(1)


if __name__ == "__main__":
    run_all_checks()
