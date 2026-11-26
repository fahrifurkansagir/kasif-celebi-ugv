import ast
from pathlib import Path
import re
import unittest
import xml.etree.ElementTree as ET

import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent
ROS2_SRC = REPO_ROOT / 'ros2_ws' / 'src'
FIRMWARE_INO = (
    REPO_ROOT
    / 'firmware'
    / 'arduino_mega_controller'
    / 'arduino_mega_controller.ino'
)


class TestWorkspaceIntegrity(unittest.TestCase):

    def test_all_python_files_parse_cleanly(self):
        py_files = sorted(
            list(ROS2_SRC.rglob('*.py')) + list((REPO_ROOT / 'tests').rglob('*.py'))
        )
        self.assertGreaterEqual(len(py_files), 15)
        for path in py_files:
            source = path.read_text(encoding='utf-8')
            try:
                ast.parse(source, filename=str(path))
            except SyntaxError as exc:
                self.fail(f'SyntaxError in {path.relative_to(REPO_ROOT)}: {exc}')

    def test_all_xml_and_xacro_files_are_well_formed(self):
        xml_files = sorted(
            list(ROS2_SRC.rglob('*.xml')) + list(ROS2_SRC.rglob('*.xacro'))
        )
        self.assertEqual(len(xml_files), 11)
        for path in xml_files:
            try:
                ET.parse(path)
            except ET.ParseError as exc:
                self.fail(f'XML ParseError in {path.relative_to(REPO_ROOT)}: {exc}')

    def test_all_yaml_configs_parse_cleanly(self):
        config_dir = ROS2_SRC / 'bringup' / 'config'
        expected = {
            'ekf.yaml': 'ekf_filter_node',
            'mapper_params_online_async.yaml': 'slam_toolbox',
            'nav2_params.yaml': 'controller_server',
        }
        for filename, top_key in expected.items():
            path = config_dir / filename
            self.assertTrue(path.is_file(), f'Missing YAML config: {path}')
            data = yaml.safe_load(path.read_text(encoding='utf-8'))
            self.assertIsInstance(data, dict)
            self.assertIn(top_key, data)

    def test_description_cmakelists_only_installs_existing_directories(self):
        desc_dir = ROS2_SRC / 'description'
        cmake_text = (desc_dir / 'CMakeLists.txt').read_text(encoding='utf-8')
        match = re.search(
            r'install\s*\(\s*DIRECTORY\s+(.*?)DESTINATION',
            cmake_text,
            flags=re.DOTALL,
        )
        self.assertIsNotNone(match, 'install(DIRECTORY ...) block missing in CMakeLists.txt')
        dirs = match.group(1).split()
        self.assertIn('urdf', dirs)
        self.assertNotIn('meshes', dirs)
        for dirname in dirs:
            self.assertTrue(
                (desc_dir / dirname).is_dir(),
                f'CMakeLists.txt references missing directory: {dirname}',
            )

    def test_bringup_setup_is_complete_and_installs_launch_and_config(self):
        setup_text = (ROS2_SRC / 'bringup' / 'setup.py').read_text(encoding='utf-8')
        self.assertNotIn('geri kalan', setup_text)
        self.assertIn('launch/*.launch.py', setup_text)
        self.assertIn('config/*.yaml', setup_text)
        self.assertIn("license='Apache-2.0'", setup_text)

    def test_img_proc_package_has_no_unused_cv_bridge_and_declares_model_path(self):
        pkg_xml = (ROS2_SRC / 'img_proc' / 'package.xml').read_text(encoding='utf-8')
        self.assertNotIn('cv_bridge', pkg_xml)
        for fname in ('ImageProcc.py', 'ImageProccLabels.py'):
            src = (ROS2_SRC / 'img_proc' / 'img_proc' / fname).read_text(encoding='utf-8')
            self.assertIn("declare_parameter('model_path'", src)
            self.assertNotIn('#RT', src)

    def test_arduino_firmware_exists_and_contains_single_complete_sketch(self):
        self.assertTrue(FIRMWARE_INO.is_file(), 'Rescued Arduino firmware missing')
        src = FIRMWARE_INO.read_text(encoding='utf-8')
        self.assertEqual(src.count('void setup()'), 1)
        self.assertEqual(src.count('void loop()'), 1)
        for required_token in (
            '#include <Adafruit_MPU6050.h>',
            '#include "DFRobot_EOxygenSensor.h"',
            'watchDogTimeout',
            'const int PWMA = 5;',
            'const int PWMB = 6;',
            'const int STBY = 11;',
            'Serial.print("O2:");',
            'Serial.print(",GX:");',
            'Serial.print(",GY:");',
            'Serial.print(",GZ:");',
            'Serial.print(",E1:");',
            'Serial.print(",E2:");',
        ):
            self.assertIn(required_token, src)

    def test_no_vscode_placeholders_hardcoded_orin_paths_or_pii_in_source(self):
        self.assertFalse((REPO_ROOT / '.vscode').exists())
        self.assertFalse((REPO_ROOT / 'ros2_ws' / '.vscode').exists())

        forbidden_patterns = [
            re.compile(r'orin@todo\.todo', re.IGNORECASE),
            re.compile(r'TODO:\s*Package description', re.IGNORECASE),
            re.compile(r'TODO:\s*License declaration', re.IGNORECASE),
            re.compile(r'/home/orin'),
            re.compile(r'\b\d{12}\b'),
            re.compile(r'@(?:hotmail|gmail|outlook|yahoo)\.', re.IGNORECASE),
            re.compile(r'\b0?\s*5\d{2}\s*\d{3}\s*\d{2}\s*\d{2}\b'),
        ]

        owned_roots = [
            REPO_ROOT / 'firmware',
            REPO_ROOT / 'ros2_ws',
            REPO_ROOT / 'scripts',
            REPO_ROOT / 'tests',
        ]
        files_to_scan = [
            REPO_ROOT / '.gitignore',
            REPO_ROOT / 'LICENSE',
            REPO_ROOT / 'NOTICE',
        ]
        for root in owned_roots:
            for path in sorted(root.rglob('*')):
                if path.is_file() and '__pycache__' not in path.parts:
                    files_to_scan.append(path)

        this_test_file = Path(__file__).resolve()
        for path in files_to_scan:
            if path.resolve() == this_test_file:
                continue
            text = path.read_text(encoding='utf-8')
            for pat in forbidden_patterns:
                self.assertIsNone(
                    pat.search(text),
                    f'Forbidden pattern {pat.pattern!r} found in {path.relative_to(REPO_ROOT)}',
                )

    def test_root_governance_and_udev_files_exist(self):
        for rel in (
            '.gitignore',
            'LICENSE',
            'NOTICE',
            'scripts/99-kasif-celebi.rules',
        ):
            path = REPO_ROOT / rel
            self.assertTrue(path.is_file(), f'Missing required file: {rel}')
            self.assertGreater(path.stat().st_size, 0)

        license_text = (REPO_ROOT / 'LICENSE').read_text(encoding='utf-8')
        self.assertIn('Apache License', license_text)
        self.assertIn('Version 2.0, January 2004', license_text)

        rules_text = (REPO_ROOT / 'scripts' / '99-kasif-celebi.rules').read_text(
            encoding='utf-8'
        )
        self.assertIn('SYMLINK+="arduino"', rules_text)
        self.assertIn('SYMLINK+="rplidar"', rules_text)

    def test_documentation_files_exist_clean_and_relative_links_resolve(self):
        doc_files = [
            REPO_ROOT / 'README.md',
            REPO_ROOT / 'docs' / 'hardware-architecture.md',
            REPO_ROOT / 'docs' / 'design-and-testing.md',
        ]
        fenced_block_re = re.compile(r'```.*?```', flags=re.DOTALL)
        md_link_re = re.compile(r'!?\[[^\]]*\]\(([^)\s]+)(?:\s+"[^"]*")?\)')
        html_attr_re = re.compile(r'(?:src|srcset|href)="([^"]+)"')
        pii_patterns = [
            re.compile(r'\b\d{12}\b'),
            re.compile(r'@(?:hotmail|gmail|outlook|yahoo)\.', re.IGNORECASE),
            re.compile(r'\b0?\s*5\d{2}\s*\d{3}\s*\d{2}\s*\d{2}\b'),
            re.compile(r'/home/orin'),
            re.compile(r'rum@rum', re.IGNORECASE),
        ]

        for doc_path in doc_files:
            self.assertTrue(doc_path.is_file(), f'Missing documentation file: {doc_path}')
            raw = doc_path.read_bytes()
            self.assertGreater(len(raw), 0, f'Empty documentation file: {doc_path}')
            self.assertFalse(
                raw.startswith(b'\xef\xbb\xbf'),
                f'UTF-8 BOM found in {doc_path.relative_to(REPO_ROOT)}',
            )
            text = raw.decode('utf-8')
            for pat in pii_patterns:
                self.assertIsNone(
                    pat.search(text),
                    f'Forbidden pattern {pat.pattern!r} found in {doc_path.relative_to(REPO_ROOT)}',
                )

            stripped = fenced_block_re.sub('', text)
            targets = md_link_re.findall(stripped) + html_attr_re.findall(stripped)
            self.assertGreater(
                len(targets),
                0,
                f'Expected relative links or images in {doc_path.relative_to(REPO_ROOT)}',
            )
            for raw_target in targets:
                target = raw_target.strip().strip('<>')
                if not target or target.startswith(('http://', 'https://', 'mailto:', '#')):
                    continue
                rel_path = target.split('#', 1)[0].split('?', 1)[0]
                if not rel_path:
                    continue
                resolved = (doc_path.parent / rel_path).resolve()
                self.assertTrue(
                    resolved.exists(),
                    f'Broken relative link {raw_target!r} in {doc_path.relative_to(REPO_ROOT)} -> {resolved}',
                )

        readme_text = (REPO_ROOT / 'README.md').read_text(encoding='utf-8')
        self.assertNotIn('```mermaid', readme_text)
        for required_ref in (
            'docs/images/demo.gif',
            'docs/images/system-architecture-dark.svg',
            'docs/images/system-architecture-light.svg',
            'docs/hardware-architecture.md',
            'docs/design-and-testing.md',
        ):
            self.assertIn(required_ref, readme_text)

        opening = '\n'.join(readme_text.splitlines()[:15]).lower()
        for banned_opening in ('graduation project', 'bitirme projesi', 'undergraduate thesis'):
            self.assertNotIn(banned_opening, opening)


if __name__ == '__main__':
    unittest.main()
