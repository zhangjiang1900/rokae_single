# Copyright (c) WheelLoong - All Rights Reserved.
#
# Unauthorized copying of this file, via any medium is strictly prohibited
# Proprietary and confidential
# Author: Min.Wu <wumin@openloong.net>, 2026/02/09

import yaml
import re
import os


class ErrorGenerator:
    def __init__(self, yaml_path: str):
        with open(yaml_path, 'r', encoding='utf-8') as f:
            self.data = yaml.load(f, Loader=yaml.BaseLoader)
        self.error_data = self._parse_yaml()

    def _to_camel_case(self, text: str, prefix="k") -> str:
        """符合 Google Style 的枚举成员命名: kServiceCrash."""
        s = re.sub(r'[^a-zA-Z0-9]+', ' ', text)
        words = s.split()
        return prefix + "".join(word.capitalize() for word in words)

    def _to_upper_snake(self, text: str) -> str:
        """符合 PEP 8 的枚举成员命名: SERVICE_CRASH."""
        s = re.sub(r'[^a-zA-Z0-9]+', '_', text)
        s = re.sub(r'([a-z0-9])([A-Z])', r'\1_\2', s)
        return s.upper().strip('_').replace('__', '_')

    def _parse_yaml(self):
        """将 YAML 解析为结构化数据，供不同生成器使用."""
        parsed = []
        for mod_key, content in self.data.items():
            mod_id = int(mod_key.split('_')[0])
            mod_name_raw = mod_key.split('_', 1)[1]

            base_name = "".join(x.capitalize() for x in mod_name_raw.split('_'))

            module_info = {
                "base_name": base_name,
                "mod_id": mod_id,
                "errors": []
            }

            errors = content.get('errors') or {}
            for e_id, e_info in errors.items():
                full_code = mod_id * 10000 + int(e_id)
                module_info["errors"].append({
                    "key": e_info['key'],
                    "full_code": full_code
                })
            parsed.append(module_info)
        return parsed

    def generate_cpp(self, output_path):
        lines = [
            "/*",
            " * Copyright (c) WheelLoong - All Rights Reserved",
            " * Unauthorized copying of this file, via any medium is "
            "strictly prohibited",
            " * Proprietary and confidential",
            " */",
            "",
            "// This file is auto-generated. Do not edit manually.",
            "",
            "#pragma once",
            "",
            "namespace wheel_error_code",
            "{",
            ""
        ]

        for mod in self.error_data:
            enum_name = f"{mod['base_name']}ErrorCode"
            lines.append(f"enum class {enum_name} : int32_t")
            lines.append("{")
            # 自动注入 Success
            lines.append("  kSuccess = 0,")
            for err in mod["errors"]:
                enum_value = self._to_camel_case(err["key"])
                lines.append(
                    f"  {enum_value} = "
                    f"{err['full_code']},"
                )
            lines.append("};")
            lines.append("")

        lines.append("}  // namespace wheel_error_code")
        self._write_file(output_path, lines)

    def generate_python(self, output_path):
        lines = [
            "# Copyright (c) WheelLoong - All Rights Reserved.",
            "#",
            "# Unauthorized copying of this file, via any medium is",
            "# strictly prohibited",
            "# Proprietary and confidential",
            "",
            "# This file is auto-generated. Do not edit manually.",
            "",
            "from enum import IntEnum, unique",
            "",
            ""
        ]

        for mod in self.error_data:
            lines.append("@unique")
            class_name = f"{mod['base_name']}ErrorCode"
            lines.append(f"class {class_name}(IntEnum):")
            # 自动注入 SUCCESS
            lines.append("    SUCCESS = 0")

            for err in mod["errors"]:
                member_name = self._to_upper_snake(err['key'])
                lines.append(f"    {member_name} = {err['full_code']}")
            lines.append("")
            lines.append("")
        self._write_file(output_path, lines)

    def _write_file(self, path, lines):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'w', encoding='utf-8') as f:
            f.write("\n".join(lines).strip() + "\n")
        print(f"Generated: {path}")


def main():
    current_dir = os.path.dirname(os.path.abspath(__file__))
    project_root = os.path.join(current_dir, "..")
    gen = ErrorGenerator(os.path.join(project_root, "config/error_code.yaml"))
    gen.generate_cpp(
        os.path.join(project_root, "include/wheel_error_code/error_code_types.hpp")
    )
    gen.generate_python(
        os.path.join(project_root, "python/wheel_error_code/error_code_types.py")
    )


if __name__ == "__main__":
    main()
