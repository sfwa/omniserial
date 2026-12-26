"""Every protocol and layer can be left out of a build; the library builds without warnings at
stricter settings than its own."""

import os
import subprocess
import unittest

import omni

FLAGS = ['OMNI_PULSE', 'OMNI_DSHOT', 'OMNI_FOURPM', 'OMNI_SBUS', 'OMNI_CRSF', 'OMNI_IBUS', 'OMNI_DSM', 'OMNI_SRXL2',
         'OMNI_ESC_TELEM', 'OMNI_ESC_BOOT', 'OMNI_AP_BOOT', 'OMNI_PORTS', 'OMNI_DETECT', 'OMNI_DIAGNOSTICS']


def compile_all(defines, extra=()):
    src = os.path.join(omni.ROOT, 'src')
    files = sorted(os.path.join(src, f) for f in os.listdir(src) if f.endswith('.c'))
    files.append(os.path.join(omni.ROOT, 'tests', 'host_hal.c'))
    cmd = [omni.CC, '-std=c11', '-fsyntax-only', '-Wall', '-Wextra', '-Wshadow', '-Wundef', '-Werror', '-I' + src]
    cmd += ['-D%s=%s' % kv for kv in defines.items()] + list(extra)
    for f in files:
        r = subprocess.run(cmd + [f], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True)
        if r.returncode:
            return f + '\n' + r.stdout
    return None


class Build(unittest.TestCase):
    def test_each_left_out(self):
        for flag in FLAGS:
            self.assertIsNone(compile_all({flag: 0}), flag)

    def test_codecs_alone(self):
        self.assertIsNone(compile_all({f: 0 for f in ('OMNI_PORTS', 'OMNI_DETECT')}))

    def test_conversion_warnings(self):
        self.assertIsNone(compile_all({}, ['-Wconversion', '-Wsign-conversion', '-pedantic']))

    def test_smallest_channel_count(self):
        self.assertIsNone(compile_all({'OMNI_MAX_CHANNELS': 18}))

    def test_union_groups_left_out(self):
        groups = (
            {'OMNI_SRXL2': 0, 'OMNI_IBUS': 0},
            {'OMNI_DSHOT': 0, 'OMNI_FOURPM': 0},
            {'OMNI_IBUS': 0, 'OMNI_DSM': 0, 'OMNI_SRXL2': 0, 'OMNI_ESC_TELEM': 0},
            {'OMNI_PULSE': 0, 'OMNI_DSHOT': 0, 'OMNI_FOURPM': 0},
            {'OMNI_SBUS': 0, 'OMNI_CRSF': 0, 'OMNI_IBUS': 0, 'OMNI_DSM': 0, 'OMNI_SRXL2': 0, 'OMNI_ESC_TELEM': 0},
        )
        for defs in groups:
            self.assertIsNone(compile_all(defs, ['-pedantic']), defs)


if __name__ == '__main__':
    unittest.main()
