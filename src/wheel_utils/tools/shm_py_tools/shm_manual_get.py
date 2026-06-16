# Copyright (c) WheelLoong - All Rights Reserved.
#
# Unauthorized copying of this file, via any medium is strictly prohibited
# Proprietary and confidential
# Author: Min.Wu <wumin@openloong.net>, 2026/03/18

from __future__ import annotations

from pprint import pprint

from shm_py_tools.layouts import (
    SharedMemoryBinding,
    build_supported_specs,
    load_driver_config,
)


def main() -> int:
    config = load_driver_config()
    specs = build_supported_specs(config)
    bindings: list[SharedMemoryBinding] = []

    try:
        for name, spec in specs.items():
            binding = SharedMemoryBinding(spec)
            bindings.append(binding)
            result = binding.read(enforce=True)
            print(name)
            pprint(result.value, sort_dicts=False)
            print()
    finally:
        for binding in reversed(bindings):
            binding.destroy_like_dc()

    return 0


if __name__ == "__main__":
    main()
