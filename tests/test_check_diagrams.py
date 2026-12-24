"""tools/check_diagrams.py（P02）的測試，含驗收要求的負對照：故意改錯一個狀態名稱時 exit code 不為 0。"""
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "tools"))
import check_diagrams as cd  # noqa: E402


def png_with_source(source: str) -> bytes:
    def chunk(ctype: bytes, body: bytes) -> bytes:
        return struct.pack(">I", len(body)) + ctype + body + struct.pack(">I", zlib.crc32(ctype + body))
    itxt = b"plantuml\0" + b"\x01\x00" + b"\0" + b"\0" + zlib.compress(source.encode("utf-8"))
    ihdr = struct.pack(">IIBBBBB", 1, 1, 8, 0, 0, 0, 0)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"iTXt", itxt) + chunk(b"IEND", b"")


CLASS_PUML = """@startuml class_core
package "common.world（A）" {
  enum TargetStatus {
    SEEN
    GONE
  }
  class TargetMemory {
    merge_radius_m: float
    update(label: str) : None
  }
}
package "common.mission（C）" {
  enum MissionState {
    （見 state_mission_fsm）
  }
  enum MissionEvent {
    （見 state_mission_fsm）
  }
}
@enduml
"""

FSM_PUML = """@startuml state_mission_fsm
[*] --> INIT
INIT --> RUN : START
state GROUP {
  state RUN : 跑
  state WAIT : 等
  RUN --> WAIT : PAUSE
}
GROUP --> DONE : STOP
@enduml
"""

GOOD_WORLD = '''
import enum
class TargetStatus(enum.Enum):
    SEEN = "SEEN"
    GONE = "GONE"
class TargetMemory:
    def __init__(self, merge_radius_m):
        self.merge_radius_m = merge_radius_m
        self._private = 1
    def update(self, label):
        pass
'''

GOOD_STATES = '''
import enum
class MissionState(enum.Enum):
    INIT = 1
    RUN = 2
    WAIT = 3
    DONE = 4
class MissionEvent(enum.Enum):
    START = 1
    PAUSE = 2
    STOP = 3
S, E = MissionState, MissionEvent
TRANSITIONS = {
    (S.INIT, E.START): S.RUN,
    (S.RUN, E.PAUSE): S.WAIT,
    (S.RUN, E.STOP): S.DONE,
    (S.WAIT, E.STOP): S.DONE,
}
'''


class FakeRepo:
    def __init__(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.write("diagrams/class_core.puml", CLASS_PUML)
        self.write("diagrams/state_mission_fsm.puml", FSM_PUML)
        for name in ("class_core", "state_mission_fsm"):
            src = (self.root / "diagrams" / f"{name}.puml").read_text(encoding="utf-8")
            (self.root / "diagrams" / f"{name}.png").write_bytes(png_with_source(src))
        self.write("common/__init__.py", "")
        self.write("common/world.py", GOOD_WORLD)

    def write(self, rel, text):
        p = self.root / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(text, encoding="utf-8")

    def write_diagram(self, text):
        self.write("diagrams/class_core.puml", text)
        (self.root / "diagrams" / "class_core.png").write_bytes(png_with_source(text))

    def errors(self):
        return cd.run(self.root).errors

    def close(self):
        self.tmp.cleanup()


class CheckDiagramsTest(unittest.TestCase):
    def setUp(self):
        self.repo = FakeRepo()

    def tearDown(self):
        self.repo.close()

    def test_consistent_repo_passes(self):
        self.assertEqual(self.repo.errors(), [])
        notes = cd.run(self.repo.root).notes
        self.assertTrue(any("states.py" in n for n in notes))  # 狀態機未檢查要明確列出

    def test_missing_png(self):
        (self.repo.root / "diagrams" / "class_core.png").unlink()
        self.assertTrue(any("class_core.png 不存在" in e for e in self.repo.errors()))

    def test_stale_png(self):
        self.repo.write("diagrams/class_core.puml", CLASS_PUML.replace("SEEN", "SEEN\n    TAKEN"))
        errors = self.repo.errors()
        self.assertTrue(any("class_core.png 比" in e for e in errors))
        self.assertTrue(any("TAKEN" in e for e in errors))  # 程式也少了 TAKEN

    def test_renamed_method_is_an_error(self):
        self.repo.write("common/world.py", GOOD_WORLD.replace("def update", "def update_points"))
        errors = self.repo.errors()
        self.assertTrue(any("缺少圖上的方法 ['update']" in e for e in errors))
        self.assertTrue(any("['update_points']" in e for e in errors))

    def test_static_method_on_diagram_matches_code(self):
        # {static} 寫法的方法要算進圖上的方法；負對照：圖上拿掉後回報程式有圖上沒有的公開方法
        code = GOOD_WORLD + "    @staticmethod\n    def from_points(points):\n        pass\n"
        self.repo.write("common/world.py", code)
        with_static = CLASS_PUML.replace("    update(label: str) : None",
                                         "    update(label: str) : None\n    {static} from_points(points: list) : TargetMemory")
        self.repo.write_diagram(with_static)
        self.assertEqual(self.repo.errors(), [])
        self.repo.write_diagram(CLASS_PUML)
        self.assertTrue(any("['from_points']" in e for e in self.repo.errors()))

    def test_extra_public_class_and_field(self):
        self.repo.write("common/world.py", GOOD_WORLD + "\nclass Extra:\n    pass\n")
        self.assertTrue(any("公開類別 Extra" in e for e in self.repo.errors()))
        self.repo.write("common/world.py", GOOD_WORLD.replace("self._private", "self.public_extra"))
        self.assertTrue(any("public_extra" in e for e in self.repo.errors()))

    def write_extra_diagram(self, body):
        text = f"@startuml class_extra\n{body}\n@enduml\n"
        self.repo.write("diagrams/class_extra.puml", text)
        (self.repo.root / "diagrams" / "class_extra.png").write_bytes(png_with_source(text))

    def test_package_split_over_two_diagrams(self):
        # common.world 的 Extra 定義在另一張圖：兩張圖合起來才和程式一致
        self.repo.write("common/world.py", GOOD_WORLD + "\nclass Extra:\n    def go(self):\n        pass\n")
        self.write_extra_diagram('class TargetMemory <<ref>>\npackage "common.world（A）" {\n  class Extra {\n'
                                 '    go() : None\n  }\n}\nExtra --> TargetMemory')
        self.assertEqual(self.repo.errors(), [])
        self.write_extra_diagram('package "common.world（A）" {\n  class Extra {\n    stop() : None\n  }\n}')
        self.assertTrue(any("Extra 缺少圖上的方法 ['stop']" in e for e in self.repo.errors()))

    def test_ref_without_definition_and_duplicate_definition(self):
        self.write_extra_diagram("class Nowhere <<ref>>")
        self.assertTrue(any("<<ref>> Nowhere" in e for e in self.repo.errors()))
        self.write_extra_diagram('package "common.world（A）" {\n  class TargetMemory {\n    merge_radius_m: float\n'
                                 '    update(label: str) : None\n  }\n}')
        self.assertTrue(any("TargetMemory 已在" in e for e in self.repo.errors()))

    def test_fsm_line_with_two_events_is_two_transitions(self):
        fsm = cd.parse_fsm("state A\nstate B\nA -down-> B : GO\\nRUN\n")
        self.assertEqual(fsm.transitions, {("A", "GO", "B"), ("A", "RUN", "B")})

    def test_file_outside_any_package(self):
        self.repo.write("common/stray.py", "x = 1\n")
        self.assertTrue(any("common/stray.py 不屬於" in e for e in self.repo.errors()))

    def test_fsm_consistent(self):
        self.repo.write("common/mission/states.py", GOOD_STATES)
        self.assertEqual(self.repo.errors(), [])

    def test_fsm_negative_control_renamed_state_fails_with_nonzero_exit(self):
        self.repo.write("common/mission/states.py", GOOD_STATES.replace("WAIT", "WAITING"))
        self.assertTrue(any("WAIT" in e for e in self.repo.errors()))
        proc = subprocess.run([sys.executable, str(REPO / "tools" / "check_diagrams.py"), "--root", str(self.repo.root)],
                              capture_output=True, env={"PYTHONUTF8": "1", **__import__("os").environ})
        self.assertNotEqual(proc.returncode, 0)

    def test_fsm_missing_group_transition(self):
        self.repo.write("common/mission/states.py", GOOD_STATES.replace("    (S.WAIT, E.STOP): S.DONE,\n", ""))
        self.assertTrue(any("WAIT --STOP--> DONE" in e for e in self.repo.errors()))


class RealRepoTest(unittest.TestCase):
    def test_real_fsm_counts_match_diagram_text(self):
        fsm = cd.parse_fsm((REPO / "diagrams" / "state_mission_fsm.puml").read_text(encoding="utf-8"))
        self.assertEqual(len(fsm.states), 12)   # 類別圖：MissionState 12 個
        self.assertEqual(len(fsm.events), 26)   # 類別圖：MissionEvent 26 個

    def test_real_repo_has_no_errors(self):
        self.assertEqual(cd.run(REPO).errors, [])


if __name__ == "__main__":
    unittest.main()
