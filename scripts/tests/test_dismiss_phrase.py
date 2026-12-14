"""Host tests for voice dismissal phrase matching and silent close wiring."""

import os
import shlex
import shutil
import subprocess
import tempfile
import textwrap
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]


class DismissPhraseTests(unittest.TestCase):
    def compile_and_run(self, driver):
        compiler = shlex.split(os.environ.get("CXX", "c++"))
        if not compiler or shutil.which(compiler[0]) is None:
            self.skipTest("requires a host C++20 compiler")
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            source = path / "dismiss_phrase_test.cc"
            source.write_text(driver, encoding="utf-8")
            executable = path / "dismiss_phrase_test"
            compiled = subprocess.run(
                compiler + ["-std=c++20", f"-I{ROOT / 'main'}", str(source), "-o", str(executable)],
                capture_output=True,
                text=True,
            )
            self.assertEqual(compiled.returncode, 0, compiled.stdout + compiled.stderr)
            result = subprocess.run([str(executable)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_dismiss_phrase_matches_expected_commands_without_false_positives(self):
        driver = textwrap.dedent(r'''
            #include <cassert>
            #include <iostream>
            #include "dismiss_phrase.h"

            int main() {
                const char* positives[] = {
                    "退下",
                    "退下。",
                    "你先退下吧！",
                    "好了，你可以退下了。",
                    "保持安静",
                    "请保持安静！",
                    "给我保持安静",
                    "安静点吧",
                    "安静一下",
                    "先安静一会儿",
                    "别说话了",
                    "不要说话",
                    "结束对话",
                    "小智，退下吧",
                    "小度小度，保持安静",
                    "进入休眠",
                    "去休息吧",
                };
                for (const char* s : positives) {
                    if (!IsDismissPhrase(s)) {
                        std::cerr << "Expected match for: " << s << "\n";
                        return 1;
                    }
                }

                const char* negatives[] = {
                    "",
                    "   ",
                    "。。。",
                    "古代皇帝为什么说退下？",
                    "怎么让宝宝保持安静",
                    "这里很安静",
                    "我先休息一下",
                    "今天天气怎么样",
                    "安静的夜晚",
                    "帮我把音量调静音",
                    "退下之后发生了什么",
                };
                for (const char* s : negatives) {
                    if (IsDismissPhrase(s)) {
                        std::cerr << "Unexpected match for: " << s << "\n";
                        return 2;
                    }
                }
                return 0;
            }
        ''')
        self.compile_and_run(driver)

    def test_application_and_mcp_tools_wire_silent_dismiss(self):
        application_src = (ROOT / "main/application.cc").read_text(encoding="utf-8")
        self.assertIn("IsDismissPhrase(message)", application_src)
        self.assertIn("CloseChatSessionNow();", application_src)
        self.assertIn("Ignoring tts start while audio channel is closed", application_src)

        mcp_tools_src = (ROOT / "main/mcp_tools.cc").read_text(encoding="utf-8")
        self.assertIn('"self.conversation.close"', mcp_tools_src)
        self.assertIn("CloseChatSession()", mcp_tools_src)


if __name__ == "__main__":
    unittest.main()
