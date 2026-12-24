"""common/mission/states.py 的測試：與 diagrams/state_mission_fsm.puml 逐項比對，並檢查逾時與事件處理。

執行（repo 根目錄）：python -m unittest discover -s tests -v
圖的解析用 tools/check_diagrams.py 的 parse_fsm；它的負對照（改名、少一條、不支援的箭頭）在這裡。
"""
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from common.mission.states import (  # noqa: E402
    TRANSITIONS,
    MissionEvent,
    MissionMachine,
    MissionState,
)
from tools import check_diagrams  # noqa: E402

PUML = ROOT / "diagrams" / "state_mission_fsm.puml"


def parse_fsm(text):
    """回傳 (狀態集合, 事件集合, 轉移集合)；解析器與 tools/check_diagrams.py 共用一份。"""
    fsm = check_diagrams.parse_fsm(text)
    return fsm.states, fsm.events, fsm.transitions


def code_fsm():
    transitions = {(s.name, e.name, d.name) for (s, e), d in TRANSITIONS.items()}
    return {s.name for s in MissionState}, {e.name for e in MissionEvent}, transitions


class DiagramConsistencyTest(unittest.TestCase):
    def setUp(self):
        self.text = PUML.read_text(encoding="utf-8")

    def test_states_events_transitions_match_diagram(self):
        d_states, d_events, d_trans = parse_fsm(self.text)
        c_states, c_events, c_trans = code_fsm()
        self.assertEqual(d_states, c_states)
        self.assertEqual(d_events, c_events)
        self.assertEqual(d_trans - c_trans, set(), "圖上有、程式沒有")
        self.assertEqual(c_trans - d_trans, set(), "程式有、圖上沒有")

    def test_counts_match_docs(self):
        # docs/01 第 4 節與類別圖都寫 12 個狀態、26 個事件
        self.assertEqual(len(MissionState), 12)
        self.assertEqual(len(MissionEvent), 26)
        self.assertNotIn("ACTIVE", {s.name for s in MissionState})

    def test_negative_control_renamed_state_is_detected(self):
        broken = self.text.replace("APPROACH_TARGET", "APPROACH")
        d_states, _, d_trans = parse_fsm(broken)
        c_states, _, c_trans = code_fsm()
        self.assertNotEqual(d_states, c_states)
        self.assertNotEqual(d_trans, c_trans)

    def test_negative_control_removed_transition_is_detected(self):
        broken = self.text.replace("GRASP -up-> RECOVERY : GRASP_FAILED\n", "")
        self.assertNotEqual(broken, self.text, "圖上找不到要刪的那一行，負對照沒有作用")
        self.assertNotEqual(parse_fsm(broken)[2], code_fsm()[2])

    def test_parser_rejects_unsupported_arrow_syntax(self):
        with self.assertRaises(ValueError):
            parse_fsm(self.text + "\nGRASP -[#red]-> DONE : ALL_DONE\n")
        with self.assertRaises(ValueError):
            parse_fsm(self.text + "\nGRASP->DONE : ALL_DONE\n")

    def test_parser_ignores_arrows_in_notes_and_comments(self):
        extra = ("\nnote right of DONE\n  GRASP --> DONE : ALL_DONE\nend note\n"
                 "/' GRASP --> DONE : ALL_DONE '/\n/'\nGRASP --> DONE : ALL_DONE\n'/\n")
        self.assertEqual(parse_fsm(self.text + extra)[2], parse_fsm(self.text)[2])

    def test_parser_expands_active_group(self):
        _, _, d_trans = parse_fsm(self.text)
        active = {"SELECT_TASK", "NAVIGATE", "APPROACH_TARGET", "GRASP", "RELEASE",
                  "CROSS_BRIDGE", "OPEN_DOOR"}
        for s in active:
            self.assertIn((s, "SAFETY_STOP", "ESTOP"), d_trans)
        self.assertNotIn(("INIT", "SAFETY_STOP", "ESTOP"), d_trans)
        self.assertIn(("INIT", "SAFETY_STOP", "DONE"), d_trans)


class TimeoutTest(unittest.TestCase):
    def test_every_state_has_positive_timeout(self):
        m = MissionMachine()
        for s in MissionState:
            self.assertGreater(m.timeout_s(s), 0, s)

    def test_every_non_terminal_state_has_finite_timeout(self):
        m = MissionMachine()
        for s in MissionState:
            if s in (MissionState.ESTOP, MissionState.DONE):
                self.assertEqual(m.timeout_s(s), math.inf)
            else:
                self.assertTrue(math.isfinite(m.timeout_s(s)), s)

    def test_every_finite_timeout_state_has_a_timeout_exit(self):
        # 有限逾時的狀態，逾時後一定有路可走（INIT 由 MissionNode 改送 SENSORS_MISSING）
        for s in MissionState:
            if s in (MissionState.ESTOP, MissionState.DONE):
                continue
            event = MissionEvent.SENSORS_MISSING if s is MissionState.INIT else MissionEvent.STEP_TIMEOUT
            self.assertIn((s, event), TRANSITIONS, s)

    def test_override_and_reject_non_positive(self):
        m = MissionMachine(timeouts_s={MissionState.NAVIGATE: 60.0})
        self.assertEqual(m.timeout_s(MissionState.NAVIGATE), 60.0)
        with self.assertRaises(ValueError):
            MissionMachine(timeouts_s={MissionState.GRASP: 0.0})


class FireTest(unittest.TestCase):
    def run_events(self, *events, start=MissionState.INIT):
        m = MissionMachine(state=start)
        for e in events:
            m.fire(e)
        return m.state

    def test_task1_happy_path(self):
        E, S = MissionEvent, MissionState
        m = MissionMachine()
        path = [
            (E.SENSORS_READY, S.LOCALIZE), (E.LOCALIZED, S.SELECT_TASK),
            (E.TASK_SELECTED, S.NAVIGATE), (E.ARRIVED_VIEWPOINT, S.SELECT_TASK),
            (E.TASK_SELECTED, S.NAVIGATE), (E.ARRIVED_TARGET, S.APPROACH_TARGET),
            (E.ALIGNED, S.GRASP), (E.GRASP_OK, S.SELECT_TASK),
            (E.TASK_SELECTED, S.NAVIGATE), (E.ARRIVED_HOME_WITH_TARGET, S.RELEASE),
            (E.RELEASED, S.SELECT_TASK), (E.ALL_DONE, S.DONE),
        ]
        for event, expected in path:
            self.assertEqual(m.fire(event), expected, event)

    def test_task2_bridge_relocalizes_then_returns_home(self):
        E, S = MissionEvent, MissionState
        state = self.run_events(E.SENSORS_READY, E.LOCALIZED, E.TASK_SELECTED, E.ARRIVED_BRIDGE)
        self.assertIs(state, S.CROSS_BRIDGE)
        m = MissionMachine(state=state)
        self.assertIs(m.fire(E.BEHAVIOR_DONE), S.LOCALIZE)  # D11 過橋後重設 AMCL
        self.assertIs(m.fire(E.LOCALIZED), S.SELECT_TASK)
        self.assertIs(m.fire(E.TASK_SELECTED), S.NAVIGATE)
        self.assertIs(m.fire(E.ARRIVED_HOME), S.DONE)

    def test_safety_stop_from_every_active_state_and_clear_goes_to_recovery(self):
        E, S = MissionEvent, MissionState
        for s in (S.SELECT_TASK, S.NAVIGATE, S.APPROACH_TARGET, S.GRASP, S.RELEASE,
                  S.CROSS_BRIDGE, S.OPEN_DOOR, S.RECOVERY):
            m = MissionMachine(state=s)
            self.assertIs(m.fire(E.SAFETY_STOP), S.ESTOP, s)
            self.assertIs(m.fire(E.SAFETY_CLEAR), S.RECOVERY, s)

    def test_safety_stop_before_localized_ends_mission(self):
        # 負對照在上一個測試：ACTIVE 內急停是 ESTOP，不是 DONE
        for s in (MissionState.INIT, MissionState.LOCALIZE):
            self.assertIs(MissionMachine(state=s).fire(MissionEvent.SAFETY_STOP), MissionState.DONE, s)

    def test_safety_stop_handled_in_every_state(self):
        for s in MissionState:
            if s in (MissionState.ESTOP, MissionState.DONE):
                continue
            self.assertIn((s, MissionEvent.SAFETY_STOP), TRANSITIONS, s)

    def test_estop_holds_on_every_event_except_clear(self):
        for e in MissionEvent:
            if e is MissionEvent.SAFETY_CLEAR:
                continue
            m = MissionMachine(state=MissionState.ESTOP)
            self.assertIs(m.fire(e), MissionState.ESTOP, e)

    def test_done_is_terminal(self):
        for e in MissionEvent:
            self.assertIs(MissionMachine(state=MissionState.DONE).fire(e), MissionState.DONE, e)

    def test_invalid_event_keeps_state(self):
        m = MissionMachine(state=MissionState.GRASP)
        self.assertIs(m.fire(MissionEvent.ARRIVED_TARGET), MissionState.GRASP)

    def test_timeouts_lead_to_recovery_then_done(self):
        E, S = MissionEvent, MissionState
        m = MissionMachine(state=S.NAVIGATE)
        self.assertIs(m.fire(E.STEP_TIMEOUT), S.RECOVERY)
        self.assertIs(m.fire(E.STEP_TIMEOUT), S.DONE)
        self.assertIs(MissionMachine(state=S.LOCALIZE).fire(E.STEP_TIMEOUT), S.DONE)


if __name__ == "__main__":
    unittest.main()
