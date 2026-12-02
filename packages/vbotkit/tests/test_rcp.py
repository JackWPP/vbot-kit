"""``vbotkit.device.rcp`` 的离线测试。

全部使用假 action 客户端与假 ROS 会话，默认不连接机器狗、不启动 rclpy。
覆盖：预设 goal 的字段与 completion 语义、DAG_SPEC 归一与拒绝不支持的命令、
取消的“请求≠终态”语义、``/rcp/trace`` 只读快照、错误码/stage/退出码，
以及“没收到终态就不许写 completed_signal”这一条硬约束。
"""

from __future__ import annotations

import unittest

import support  # noqa: F401  （把 src 放进 sys.path）

from vbotkit.device import rcp
from vbotkit.errors import Code, Stage, VbotError, exit_code_for

ALLOWED_COMPLETION = {
    "observation_only",
    "commanded_only",
    "action_continues",
    "completed_signal",
}

PRESET_GOAL_OK = {
    "duration_ms": 1500,
    "error_category": 0,
}

#: ``/rcp/trace`` 样本文本（字段名取自 function_msgs/msg/TraceEvent.msg）。
TRACE_EVENT = {
    "request_id": "req-1",
    "event_type": 2,
    "timestamp": "2026-12-01T03:00:00.000Z",
    "payload_json": '{"task_name": "waving", "duration_ms": 1500}',
    "trace_id": "trace-1",
    "parent_id": "",
    "task_level": 0,
    "subtask_name": "",
}


def submit_outcome(
    *,
    server_available=True,
    accepted=True,
    timed_out=False,
    result_received=True,
    status_code=4,
    status_name="STATUS_SUCCEEDED",
    result=None,
    feedback=None,
    feedback_count=0,
    goal_id="0123456789abcdef0123456789abcdef",
    elapsed_ms=1200,
):
    """按 ``RcpActionClient.submit`` 契约构造返回（不依赖 rclpy）。"""
    if result is None and result_received:
        result = dict(PRESET_GOAL_OK)
    return {
        "server_available": server_available,
        "goal_id": goal_id if accepted else None,
        "accepted": accepted,
        "elapsed_ms": elapsed_ms,
        "timed_out": timed_out,
        "result_received": result_received,
        "status_code": status_code if result_received else None,
        "status_name": status_name if result_received else None,
        "result": result if result_received else None,
        "feedback": feedback,
        "feedback_count": feedback_count,
    }


def cancel_outcome(
    *,
    active_goal=True,
    cancel_accepted=True,
    goals_canceling=1,
    timed_out=False,
    result_received=True,
    error_category=rcp.CANCELLED_BY_USER,
    status_code=5,
    status_name="STATUS_CANCELED",
    result=None,
    goal_id="0123456789abcdef0123456789abcdef",
    elapsed_ms=500,
):
    """按 ``RcpActionClient.cancel`` 契约构造返回。"""
    if result is None and result_received:
        result = {"duration_ms": 800, "error_category": error_category}
    return {
        "active_goal": active_goal,
        "cancel_accepted": cancel_accepted,
        "goals_canceling": goals_canceling,
        "goal_id": goal_id if active_goal else None,
        "elapsed_ms": elapsed_ms,
        "timed_out": timed_out,
        "result_received": result_received,
        "status_code": status_code if result_received else None,
        "status_name": status_name if result_received else None,
        "result": result if result_received else None,
        "feedback": None,
        "feedback_count": 0,
    }


class FakeActionClient:
    """实现 ``RcpActionClient`` 的 submit/cancel 契约的假客户端。"""

    def __init__(self, submit=None, cancel=None):
        self._submit = submit
        self._cancel = cancel
        self.submit_calls = []
        self.cancel_calls = []
        self.destroyed = False

    def submit(self, goal_fields, *, timeout_s, wait):
        self.submit_calls.append(
            {"goal_fields": goal_fields, "timeout_s": timeout_s, "wait": wait}
        )
        if self._submit is None:
            return submit_outcome(result_received=wait)
        if callable(self._submit):
            return self._submit(goal_fields, timeout_s=timeout_s, wait=wait)
        return dict(self._submit)

    def cancel(self, *, timeout_s, wait):
        self.cancel_calls.append({"timeout_s": timeout_s, "wait": wait})
        if self._cancel is None:
            return cancel_outcome()
        if callable(self._cancel):
            return self._cancel(timeout_s=timeout_s, wait=wait)
        return dict(self._cancel)

    def destroy(self):
        self.destroyed = True


class FakeRos:
    """实现 RosSession.wait_sample 的假会话（只用于 /rcp/trace）。"""

    def __init__(self, samples=None, error=None):
        self.samples = dict(samples or {})
        self.error = error
        self.sample_calls = []

    def wait_sample(self, topic, type_str, qos, timeout):
        self.sample_calls.append(
            {"topic": topic, "type": type_str, "qos": qos, "timeout": timeout}
        )
        if self.error is not None:
            raise self.error
        return {"sample": self.samples[topic], "age_ms": 42}


class RcpTestBase(unittest.TestCase):
    """每个用例前后重置默认 action 客户端单例，避免互相污染。"""

    def setUp(self):
        self._original_factory = rcp._CLIENT_FACTORY
        self._original_client = rcp._DEFAULT_CLIENT
        rcp._DEFAULT_CLIENT = None

    def tearDown(self):
        rcp.close_default_client()
        rcp._CLIENT_FACTORY = self._original_factory
        rcp._DEFAULT_CLIENT = self._original_client

    def assert_vbot_error(self, code, callable_, *args, **kwargs):
        with self.assertRaises(VbotError) as caught:
            callable_(*args, **kwargs)
        error = caught.exception
        self.assertEqual(error.code, code, error.message)
        return error

    def assert_completion(self, payload):
        self.assertIn(payload["completion"], ALLOWED_COMPLETION)


# ---------------------------------------------------------------------------
# 预设动作
# ---------------------------------------------------------------------------


class PresetTests(RcpTestBase):
    def test_preset_builds_documented_preset_goal(self):
        client = FakeActionClient()
        result = rcp.preset(
            None, {"preset": "actions/WAVE.json"}, action_client=client
        )
        call = client.submit_calls[0]
        self.assertEqual(
            call["goal_fields"],
            {
                "source": "vbotkit",
                "input_type": 2,
                "input_dag_preset_ref": {
                    "relative_path": "actions/WAVE.json",
                    "template_args": [],
                },
                "has_user_interaction_context": False,
            },
        )
        self.assertTrue(call["wait"])
        self.assertEqual(call["timeout_s"], rcp.DEFAULT_TIMEOUT_MS / 1000.0)
        self.assertEqual(result["action"], "rcp_preset")
        self.assertEqual(result["preset"], "actions/WAVE.json")
        self.assertEqual(result["input_type_name"], "DAG_PRESET_REF")
        self.assertEqual(rcp.INPUT_TYPE["DAG_PRESET_REF"], 2)
        self.assert_completion(result)

    def test_preset_terminal_result_is_completed_signal(self):
        client = FakeActionClient()
        result = rcp.preset(
            None, {"preset": "actions/WAVE.json"}, action_client=client
        )
        self.assertEqual(result["completion"], "completed_signal")
        self.assertTrue(result["result_received"])
        self.assertEqual(
            result["error_category"], {"code": 0, "name": "NONE", "ok": True}
        )
        self.assertEqual(result["duration_ms"], 1500)
        self.assertEqual(result["status"]["code"], 4)
        self.assertEqual(result["status"]["name"], "STATUS_SUCCEEDED")
        self.assertIn("终态", result["note"])

    def test_preset_payload_reports_accepted_and_status_name(self):
        result = rcp.preset(
            None, {"preset": "actions/WAVE.json"}, action_client=FakeActionClient()
        )
        self.assertIs(result["accepted"], True)
        self.assertEqual(result["status_name"], "STATUS_SUCCEEDED")
        self.assertEqual(result["status"]["code"], 4)

    def test_preset_feedback_snapshot_is_passed_through(self):
        feedback = {
            "current_node": "wave",
            "completed_nodes": 2,
            "total_nodes": 5,
            "progress_pct": 40,
        }
        client = FakeActionClient(
            submit=submit_outcome(feedback=feedback, feedback_count=7)
        )
        result = rcp.preset(
            None, {"preset": "actions/WAVE.json"}, action_client=client
        )
        self.assertEqual(result["feedback"], feedback)
        self.assertEqual(result["feedback_count"], 7)

    def test_preset_rejects_non_object_feedback(self):
        client = FakeActionClient(
            submit=submit_outcome(feedback=["current_node"], feedback_count=1)
        )
        error = self.assert_vbot_error(
            Code.PROTOCOL_ERROR,
            rcp.preset,
            None,
            {"preset": "actions/WAVE.json"},
            action_client=client,
        )
        self.assertIn("feedback", error.message)

    def test_preset_without_wait_is_commanded_only(self):
        client = FakeActionClient()
        result = rcp.preset(
            None,
            {"preset": "actions/WAVE.json", "wait": False},
            action_client=client,
        )
        self.assertFalse(client.submit_calls[0]["wait"])
        self.assertEqual(result["completion"], "commanded_only")
        self.assertNotEqual(result["completion"], "completed_signal")
        self.assertFalse(result["result_received"])
        self.assertIsNone(result["result"])
        self.assertIn("受理", result["note"])

    def test_preset_terminal_failure_keeps_result_and_names_category(self):
        client = FakeActionClient(
            submit=submit_outcome(
                result={"duration_ms": 100, "error_category": 8}
            )
        )
        result = rcp.preset(None, {"preset": "actions/BACK_OFF.json"}, action_client=client)
        self.assertEqual(result["completion"], "completed_signal")
        self.assertEqual(
            result["error_category"],
            {"code": 8, "name": "CANCELLED_BY_USER", "ok": False},
        )
        self.assertIn("终态", result["note"])

    def test_preset_rejected_goal_is_service_rejected(self):
        client = FakeActionClient(submit=submit_outcome(accepted=False))
        error = self.assert_vbot_error(
            Code.SERVICE_REJECTED,
            rcp.preset,
            None,
            {"preset": "actions/WAVE.json"},
            action_client=client,
        )
        self.assertEqual(error.stage, Stage.SERVICE_CALL)
        self.assertFalse(error.retryable)
        self.assertEqual(exit_code_for(error), 8)
        self.assertIn("accepted=False", error.message)
        self.assertIn("GOAL_BUSY", error.hint)
        self.assertIn("只允许一个 goal", error.hint)

    def test_preset_result_timeout_is_service_timeout_and_not_failure(self):
        client = FakeActionClient(
            submit=submit_outcome(result_received=False, timed_out=True)
        )
        error = self.assert_vbot_error(
            Code.SERVICE_TIMEOUT,
            rcp.preset,
            None,
            {"preset": "actions/WAVE.json"},
            action_client=client,
        )
        self.assertEqual(exit_code_for(error), 124)
        self.assertFalse(error.retryable)
        self.assertIn("结果未知", error.message)
        self.assertIn("不要重复提交", error.hint)
        self.assertEqual(
            error.detail["goal_id"], "0123456789abcdef0123456789abcdef"
        )

    def test_preset_admission_timeout_is_service_timeout(self):
        client = FakeActionClient(
            submit=submit_outcome(accepted=False, timed_out=True)
        )
        error = self.assert_vbot_error(
            Code.SERVICE_TIMEOUT,
            rcp.preset,
            None,
            {"preset": "actions/WAVE.json"},
            action_client=client,
        )
        self.assertIn("受理", error.message)
        self.assertIn("结果未知", error.message)

    def test_preset_missing_action_server_is_capability_unavailable(self):
        client = FakeActionClient(
            submit=submit_outcome(server_available=False, accepted=False)
        )
        error = self.assert_vbot_error(
            Code.CAPABILITY_UNAVAILABLE,
            rcp.preset,
            None,
            {"preset": "actions/WAVE.json"},
            action_client=client,
        )
        self.assertEqual(exit_code_for(error), 7)
        self.assertIn("/rcp/execute_task", error.message)
        self.assertIn("action server", error.message)

    def test_preset_template_args_are_passed_as_json_strings(self):
        client = FakeActionClient()
        rcp.preset(
            None,
            {
                "preset": "atom/rotate_param.json",
                "template_args": [
                    {"name": "task_id", "value_json": '"rotate_001"'},
                    {"name": "angle_rad", "value_json": "1.57"},
                ],
            },
            action_client=client,
        )
        template_args = client.submit_calls[0]["goal_fields"][
            "input_dag_preset_ref"
        ]["template_args"]
        self.assertEqual(
            template_args,
            [
                {"name": "task_id", "value_json": '"rotate_001"'},
                {"name": "angle_rad", "value_json": "1.57"},
            ],
        )

    def test_preset_template_args_validation(self):
        cases = [
            ([{"value_json": "1"}], "缺少参数"),  # name 必填
            ([{"name": "a"}], "value_json"),  # value_json 必填
            ([{"name": "a", "value_json": 1}], "JSON 编码后的字符串"),
            ([{"name": "a", "value_json": "{bad json"}], "不是合法 JSON"),
            (
                [
                    {"name": "a", "value_json": "1"},
                    {"name": "a", "value_json": "2"},
                ],
                "重复",
            ),
            ([{"name": "a", "value_json": "1", "extra": 1}], "没有字段"),
        ]
        for template_args, expected in cases:
            with self.subTest(template_args=template_args):
                client = FakeActionClient()
                error = self.assert_vbot_error(
                    Code.BAD_REQUEST,
                    rcp.preset,
                    None,
                    {
                        "preset": "atom/rotate_param.json",
                        "template_args": template_args,
                    },
                    action_client=client,
                )
                self.assertIn(expected, error.message)
                self.assertEqual(client.submit_calls, [])

    def test_preset_path_rules(self):
        cases = [
            ({"preset": "/abs/actions/WAVE.json"}, "绝对路径"),
            ({"preset": "../actions/WAVE.json"}, ".."),
            ({"preset": "actions/WAVE"}, ".json"),
            ({"preset": "actions\\WAVE.json"}, "POSIX"),
            ({}, "缺少参数"),
        ]
        for args, expected in cases:
            with self.subTest(args=args):
                error = self.assert_vbot_error(
                    Code.BAD_REQUEST, rcp.preset, None, args, action_client=FakeActionClient()
                )
                self.assertIn(expected, error.message)

    def test_preset_accepts_relative_path_alias_and_rejects_conflict(self):
        client = FakeActionClient()
        result = rcp.preset(
            None, {"relative_path": "actions/SITUP.json"}, action_client=client
        )
        self.assertEqual(result["preset"], "actions/SITUP.json")
        error = self.assert_vbot_error(
            Code.BAD_REQUEST,
            rcp.preset,
            None,
            {"preset": "actions/WAVE.json", "relative_path": "actions/SITUP.json"},
            action_client=FakeActionClient(),
        )
        self.assertIn("不一致", error.message)

    def test_preset_source_default_and_validation(self):
        client = FakeActionClient()
        rcp.preset(None, {"preset": "actions/WAVE.json"}, action_client=client)
        self.assertEqual(client.submit_calls[0]["goal_fields"]["source"], "vbotkit")
        client = FakeActionClient()
        rcp.preset(
            None,
            {"preset": "actions/WAVE.json", "source": "my-app"},
            action_client=client,
        )
        self.assertEqual(client.submit_calls[0]["goal_fields"]["source"], "my-app")
        self.assert_vbot_error(
            Code.BAD_REQUEST,
            rcp.preset,
            None,
            {"preset": "actions/WAVE.json", "source": "  "},
            action_client=FakeActionClient(),
        )

    def test_preset_timeout_bounds_and_override(self):
        client = FakeActionClient()
        rcp.preset(
            None,
            {"preset": "actions/WAVE.json", "timeout_ms": 5000},
            action_client=client,
        )
        self.assertEqual(client.submit_calls[0]["timeout_s"], 5.0)
        for value in (99, rcp.MAX_TIMEOUT_MS + 1):
            with self.subTest(timeout_ms=value):
                self.assert_vbot_error(
                    Code.BAD_REQUEST,
                    rcp.preset,
                    None,
                    {"preset": "actions/WAVE.json", "timeout_ms": value},
                    action_client=FakeActionClient(),
                )

    def test_preset_malformed_client_outcome_is_protocol_error(self):
        class NotDict:
            def submit(self, goal_fields, *, timeout_s, wait):
                return ["accepted"]

        self.assert_vbot_error(
            Code.PROTOCOL_ERROR,
            rcp.preset,
            None,
            {"preset": "actions/WAVE.json"},
            action_client=NotDict(),
        )

        class MissingKey:
            def submit(self, goal_fields, *, timeout_s, wait):
                outcome = submit_outcome()
                del outcome["accepted"]
                return outcome

        self.assert_vbot_error(
            Code.PROTOCOL_ERROR,
            rcp.preset,
            None,
            {"preset": "actions/WAVE.json"},
            action_client=MissingKey(),
        )

    def test_preset_result_without_error_category_is_protocol_error(self):
        client = FakeActionClient(
            submit=submit_outcome(result={"duration_ms": 10})
        )
        error = self.assert_vbot_error(
            Code.PROTOCOL_ERROR,
            rcp.preset,
            None,
            {"preset": "actions/WAVE.json"},
            action_client=client,
        )
        self.assertIn("error_category", error.message)

    def test_preset_default_client_is_lazy_and_reused(self):
        fake = FakeActionClient(submit=submit_outcome(result_received=False))
        rcp._CLIENT_FACTORY = lambda: fake
        self.assertIs(rcp.default_client(), fake)
        rcp.preset(None, {"preset": "actions/WAVE.json", "wait": False})
        rcp.preset(None, {"preset": "actions/WAVE.json", "wait": False})
        self.assertIs(rcp.default_client(), fake)
        self.assertEqual(len(fake.submit_calls), 2)
        rcp.close_default_client()
        self.assertTrue(fake.destroyed)
        self.assertIsNone(rcp._DEFAULT_CLIENT)


# ---------------------------------------------------------------------------
# 内联 DAG
# ---------------------------------------------------------------------------

WAIT_SEQUENCE = {
    "task_id": "wait_sequence_001",
    "priority": 0,
    "skip_batch_pre_check": False,
    "requires_static": False,
    "required_resources": [],
    "optional_resources": [],
    "nodes": [
        {
            "id": "first",
            "dependencies": [],
            "wait_time_ms": 0,
            "execution_timeout_ms": 2000,
            "lifecycle": "NORMAL",
            "command_type": "SleepCommand",
            "command": {"duration_ms": 500},
        },
        {
            "id": "second",
            "dependencies": ["first"],
            "wait_time_ms": 0,
            "execution_timeout_ms": 2000,
            "lifecycle": "NORMAL",
            "command_type": "SleepCommand",
            "command": {"duration_ms": 500},
        },
    ],
}


class DagTests(RcpTestBase):
    def test_dag_builds_ros_native_spec(self):
        client = FakeActionClient()
        result = rcp.dag(
            None, {"dag": WAIT_SEQUENCE, "wait": False}, action_client=client
        )
        spec = client.submit_calls[0]["goal_fields"]["input_dag_spec"]
        self.assertEqual(
            spec,
            {
                "task_id": "wait_sequence_001",
                "priority": 0,
                "skip_batch_pre_check": False,
                "requires_static": False,
                "required_resources": [],
                "optional_resources": [],
                "nodes": [
                    {
                        "id": "first",
                        "dependencies": [],
                        "wait_time_ms": 0,
                        "execution_timeout_ms": 2000,
                        "lifecycle": rcp.NODE_LIFECYCLE["NORMAL"],
                        "condition": "",
                        "command_type": rcp.COMMAND_TYPES["SLEEP_COMMAND"],
                        "command_sleep_command": {"duration_ms": 500},
                    },
                    {
                        "id": "second",
                        "dependencies": ["first"],
                        "wait_time_ms": 0,
                        "execution_timeout_ms": 2000,
                        "lifecycle": rcp.NODE_LIFECYCLE["NORMAL"],
                        "condition": "",
                        "command_type": rcp.COMMAND_TYPES["SLEEP_COMMAND"],
                        "command_sleep_command": {"duration_ms": 500},
                    },
                ],
            },
        )
        goal_fields = client.submit_calls[0]["goal_fields"]
        self.assertEqual(goal_fields["input_type"], 1)
        self.assertEqual(goal_fields["has_user_interaction_context"], False)
        self.assertEqual(result["action"], "rcp_dag")
        self.assertEqual(result["task_id"], "wait_sequence_001")
        self.assertNotIn("preconditions", spec)
        self.assertNotIn("has_preconditions", spec)
        self.assert_completion(result)

    def test_dag_does_not_mutate_input_and_barrier_defaults_to_barrier(self):
        spec_input = {
            "task_id": "greeting_001",
            "required_resources": ["SCREEN", "LIGHT"],
            "nodes": [
                {"id": "hold", "command_type": "SleepCommand"},
                {"id": "cleanup", "dependencies": ["hold"], "command_type": "BarrierCommand"},
            ],
        }
        original = repr(spec_input)
        normalised = rcp.normalise_dag_spec(spec_input)
        self.assertEqual(repr(spec_input), original)
        self.assertEqual(
            normalised["required_resources"],
            [rcp.RESOURCE_ID["SCREEN"], rcp.RESOURCE_ID["LIGHT"]],
        )
        hold, cleanup = normalised["nodes"]
        self.assertEqual(hold["lifecycle"], rcp.NODE_LIFECYCLE["NORMAL"])
        self.assertEqual(hold["command_sleep_command"], {"duration_ms": 0})
        self.assertEqual(cleanup["lifecycle"], rcp.NODE_LIFECYCLE["BARRIER"])
        self.assertEqual(cleanup["command_type"], rcp.COMMAND_TYPES["BARRIER_COMMAND"])
        self.assertEqual(cleanup["command_barrier_command"], {})

    def test_dag_lifecycle_names_and_unspecified(self):
        spec = rcp.normalise_dag_spec(
            {
                "task_id": "lifecycle_001",
                "nodes": [
                    {"id": "a", "command_type": "SleepCommand", "lifecycle": "DAEMON"},
                    {"id": "b", "command_type": "SleepCommand", "lifecycle": 3},
                    {"id": "c", "command_type": "SleepCommand", "lifecycle": "UNSPECIFIED"},
                ],
            }
        )
        self.assertEqual(spec["nodes"][0]["lifecycle"], rcp.NODE_LIFECYCLE["DAEMON"])
        self.assertEqual(spec["nodes"][1]["lifecycle"], rcp.NODE_LIFECYCLE["BARRIER"])
        self.assertEqual(spec["nodes"][2]["lifecycle"], rcp.NODE_LIFECYCLE["NORMAL"])

    def test_dag_command_type_spellings(self):
        for spelling in (
            "SleepCommand",
            "sleep_command",
            "SLEEP_COMMAND",
            "COMMAND_TYPE_SLEEP_COMMAND",
            11,
        ):
            with self.subTest(spelling=spelling):
                spec = rcp.normalise_dag_spec(
                    {
                        "task_id": "spelling_001",
                        "nodes": [{"id": "a", "command_type": spelling}],
                    }
                )
                self.assertEqual(
                    spec["nodes"][0]["command_type"],
                    rcp.COMMAND_TYPES["SLEEP_COMMAND"],
                )

    def test_dag_unsupported_command_is_capability_unavailable(self):
        for command_type in ("EmotionCommand", "HeadCommand", 5):
            with self.subTest(command_type=command_type):
                error = self.assert_vbot_error(
                    Code.CAPABILITY_UNAVAILABLE,
                    rcp.normalise_dag_spec,
                    {
                        "task_id": "emotion_001",
                        "nodes": [{"id": "a", "command_type": command_type}],
                    },
                )
                self.assertIn("SLEEP_COMMAND", error.hint)
                self.assertIn("BARRIER_COMMAND", error.hint)

    def test_dag_unknown_command_type_is_bad_request(self):
        error = self.assert_vbot_error(
            Code.BAD_REQUEST,
            rcp.normalise_dag_spec,
            {"task_id": "x", "nodes": [{"id": "a", "command_type": "FlyCommand"}]},
        )
        self.assertIn("FlyCommand", error.message)
        self.assertIn("DagNode.msg", error.hint)

    def test_dag_rejects_unsupported_schema_fields(self):
        for field in ("preconditions", "has_preconditions"):
            with self.subTest(field=field):
                spec = {"task_id": "x", "nodes": [{"id": "a", "command_type": "SleepCommand"}]}
                spec[field] = {}
                error = self.assert_vbot_error(
                    Code.CAPABILITY_UNAVAILABLE, rcp.normalise_dag_spec, spec
                )
                self.assertIn(field, error.message)

    def test_dag_rejects_non_empty_condition(self):
        for condition in ("false", "ctx.sleeping == true"):
            with self.subTest(condition=condition):
                error = self.assert_vbot_error(
                    Code.CAPABILITY_UNAVAILABLE,
                    rcp.normalise_dag_spec,
                    {
                        "task_id": "x",
                        "nodes": [
                            {
                                "id": "a",
                                "command_type": "SleepCommand",
                                "condition": condition,
                            }
                        ],
                    },
                )
                self.assertIn("condition", error.message)

    def test_dag_rejects_skip_batch_pre_check(self):
        error = self.assert_vbot_error(
            Code.BAD_REQUEST,
            rcp.normalise_dag_spec,
            {
                "task_id": "x",
                "skip_batch_pre_check": True,
                "nodes": [{"id": "a", "command_type": "SleepCommand"}],
            },
        )
        self.assertIn("skip_batch_pre_check", error.message)
        self.assertIn("预检查", error.hint)

    def test_dag_field_validation(self):
        base_node = {"id": "a", "command_type": "SleepCommand"}
        cases = [
            ({"nodes": [base_node]}, "task_id"),
            ({"task_id": "", "nodes": [base_node]}, "task_id"),
            ({"task_id": "x", "nodes": [base_node], "unknown": 1}, "没有字段"),
            ({"task_id": "x", "nodes": [{"id": "a", "command_type": "SleepCommand", "extra": 1}]}, "没有字段"),
            ({"task_id": "x", "nodes": []}, "非空数组"),
            ({"task_id": "x", "nodes": [base_node, dict(base_node)]}, "重复"),
            ({"task_id": "x", "nodes": [{"id": "a", "dependencies": ["missing"], "command_type": "SleepCommand"}]}, "不存在的节点"),
            ({"task_id": "x", "nodes": [{"id": "a", "dependencies": ["a"], "command_type": "SleepCommand"}]}, "依赖自己"),
            (
                {
                    "task_id": "x",
                    "nodes": [
                        {"id": "a", "dependencies": ["b"], "command_type": "SleepCommand"},
                        {"id": "b", "dependencies": ["a"], "command_type": "SleepCommand"},
                    ],
                },
                "有环",
            ),
            ({"task_id": "x", "nodes": [{"id": "a", "command_type": "SleepCommand", "wait_time_ms": -1}]}, "不能小于 0"),
            ({"task_id": "x", "nodes": [{"id": "a", "command_type": "SleepCommand", "wait_time_ms": True}]}, "布尔值"),
            ({"task_id": "x", "nodes": [{"id": "a", "command_type": "SleepCommand", "condition": 1}]}, "字符串"),
            ({"task_id": "x", "nodes": [{"id": "a", "command_type": "SleepCommand", "lifecycle": "SLEEPY"}]}, "lifecycle"),
            ({"task_id": "x", "nodes": [{"id": "a", "command_type": "BarrierCommand", "command": {"duration_ms": 1}}]}, "没有字段"),
            ({"task_id": "x", "nodes": [{"id": "a", "dependencies": ["b"], "command_type": "SleepCommand"}, {"id": "b", "command_type": "SleepCommand", "dependencies": ["b"]}]}, "依赖自己"),
        ]
        for spec, expected in cases:
            with self.subTest(expected=expected):
                error = self.assert_vbot_error(
                    Code.BAD_REQUEST, rcp.normalise_dag_spec, spec
                )
                self.assertIn(expected, error.message + error.hint)

    def test_dag_resource_validation(self):
        node = {"id": "a", "command_type": "SleepCommand"}
        for value, expected in (
            (["WHEELS"], "不是资源枚举"),
            (["legs"], None),
            ([99], "不是已知资源枚举值"),
            ([True], "必须是资源枚举名或整数"),
            ("LEGS", "必须是数组"),
        ):
            with self.subTest(value=value):
                spec = {"task_id": "x", "nodes": [node], "required_resources": value}
                if expected is None:
                    normalised = rcp.normalise_dag_spec(spec)
                    self.assertEqual(
                        normalised["required_resources"], [rcp.RESOURCE_ID["LEGS"]]
                    )
                else:
                    error = self.assert_vbot_error(
                        Code.BAD_REQUEST, rcp.normalise_dag_spec, spec
                    )
                    self.assertIn(expected, error.message)

    def test_dag_requires_dag_argument(self):
        error = self.assert_vbot_error(
            Code.BAD_REQUEST, rcp.dag, None, {}, action_client=FakeActionClient()
        )
        self.assertIn("dag", error.message)

    def test_dag_rejects_mixed_dag_and_top_level_fields(self):
        error = self.assert_vbot_error(
            Code.BAD_REQUEST,
            rcp.dag,
            None,
            {
                "dag": WAIT_SEQUENCE,
                "nodes": WAIT_SEQUENCE["nodes"],
                "source": "my-app",
            },
            action_client=FakeActionClient(),
        )
        self.assertIn("同时给了", error.message)

    def test_dag_accepts_top_level_spec_fields(self):
        client = FakeActionClient()
        result = rcp.dag(
            None,
            {
                "task_id": "flat_001",
                "required_resources": ["LEGS"],
                "nodes": [{"id": "only", "command_type": "SleepCommand"}],
                "wait": False,
            },
            action_client=client,
        )
        spec = client.submit_calls[0]["goal_fields"]["input_dag_spec"]
        self.assertEqual(spec["task_id"], "flat_001")
        self.assertEqual(spec["required_resources"], [rcp.RESOURCE_ID["LEGS"]])
        self.assertEqual(result["completion"], "commanded_only")

    def test_dag_without_wait_is_commanded_only(self):
        client = FakeActionClient()
        result = rcp.dag(None, {"dag": WAIT_SEQUENCE, "wait": False}, action_client=client)
        self.assertEqual(result["completion"], "commanded_only")
        self.assertFalse(result["result_received"])


# ---------------------------------------------------------------------------
# 取消
# ---------------------------------------------------------------------------


class CancelTests(RcpTestBase):
    def test_cancel_without_active_goal_is_precondition_failed(self):
        client = FakeActionClient(cancel=cancel_outcome(active_goal=False))
        error = self.assert_vbot_error(
            Code.PRECONDITION_FAILED, rcp.cancel, None, {}, action_client=client
        )
        self.assertEqual(exit_code_for(error), 11)
        self.assertIn("没有在途", error.message)
        self.assertIn("跨进程", error.hint)

    def test_cancel_accepted_without_wait_is_commanded_only(self):
        client = FakeActionClient(
            cancel=cancel_outcome(result_received=False, goals_canceling=1)
        )
        result = rcp.cancel(None, {"wait": False}, action_client=client)
        self.assertEqual(client.cancel_calls[0]["wait"], False)
        self.assertEqual(result["action"], "rcp_cancel")
        self.assertEqual(result["completion"], "commanded_only")
        self.assertNotEqual(result["completion"], "completed_signal")
        self.assertTrue(result["cancel_accepted"])
        self.assertEqual(result["goals_canceling"], 1)
        self.assertIn("CANCELING", result["note"])

    def test_cancel_terminal_cancelled_by_user(self):
        client = FakeActionClient(cancel=cancel_outcome())
        result = rcp.cancel(None, {}, action_client=client)
        self.assertEqual(result["completion"], "completed_signal")
        self.assertTrue(result["cancelled_by_user"])
        self.assertEqual(
            result["error_category"],
            {"code": 8, "name": "CANCELLED_BY_USER", "ok": False},
        )
        self.assertIn("CANCELLED_BY_USER", result["note"])

    def test_cancel_not_accepted_is_service_rejected(self):
        client = FakeActionClient(
            cancel=cancel_outcome(cancel_accepted=False, goals_canceling=0, result_received=False)
        )
        error = self.assert_vbot_error(
            Code.SERVICE_REJECTED, rcp.cancel, None, {}, action_client=client
        )
        self.assertFalse(error.retryable)
        self.assertIn("goals_canceling=0", error.message)
        self.assertIn("已经完成", error.hint)

    def test_cancel_timeout_is_service_timeout(self):
        client = FakeActionClient(
            cancel=cancel_outcome(
                cancel_accepted=False, goals_canceling=0, result_received=False, timed_out=True
            )
        )
        error = self.assert_vbot_error(
            Code.SERVICE_TIMEOUT, rcp.cancel, None, {}, action_client=client
        )
        self.assertEqual(exit_code_for(error), 124)
        self.assertIn("取消结果未知", error.message)

    def test_cancel_accepted_but_no_terminal_reports_unknown(self):
        client = FakeActionClient(
            cancel=cancel_outcome(result_received=False, timed_out=True)
        )
        result = rcp.cancel(None, {}, action_client=client)
        self.assertEqual(result["completion"], "commanded_only")
        self.assertTrue(result["timed_out"])
        self.assertFalse(result["result_received"])
        self.assertIn("结果未知", result["note"])

    def test_cancel_default_client_shares_goal_with_preset(self):
        fake = FakeActionClient(
            submit=submit_outcome(accepted=True, result_received=False),
            cancel=cancel_outcome(result_received=True, error_category=8),
        )
        rcp._CLIENT_FACTORY = lambda: fake
        submitted = rcp.preset(
            None, {"preset": "actions/WAVE.json", "wait": False}
        )
        self.assertEqual(submitted["completion"], "commanded_only")
        cancelled = rcp.cancel(None, {})
        self.assertEqual(cancelled["completion"], "completed_signal")
        self.assertTrue(cancelled["cancelled_by_user"])
        self.assertEqual(len(fake.submit_calls), 1)
        self.assertEqual(len(fake.cancel_calls), 1)


# ---------------------------------------------------------------------------
# /rcp/trace 只读快照
# ---------------------------------------------------------------------------


class TraceTests(RcpTestBase):
    def test_trace_reads_documented_route(self):
        ros = FakeRos(samples={rcp.ROUTE_RCP_TRACE["topic"]: dict(TRACE_EVENT)})
        result = rcp.trace(ros, {})
        call = ros.sample_calls[0]
        self.assertEqual(call["topic"], "/rcp/trace")
        self.assertEqual(call["type"], "function_msgs/msg/TraceEvent")
        self.assertEqual(
            call["qos"],
            {
                "reliability": "reliable",
                "durability": "transient_local",
                "history": "keep_last",
                "depth": 10,
            },
        )
        self.assertEqual(call["timeout"], 5.0)
        self.assertEqual(result["action"], "rcp_trace")
        self.assertEqual(result["completion"], "observation_only")
        self.assert_completion(result)
        self.assertEqual(result["event_type"], 2)
        self.assertEqual(result["event_type_name"], "TASK_COMPLETED")
        self.assertEqual(
            result["payload"], {"task_name": "waving", "duration_ms": 1500}
        )
        self.assertIsNone(result["matched_request_id"])
        self.assertEqual(result["age_ms"], 42)

    def test_trace_request_id_filter(self):
        ros = FakeRos(samples={rcp.ROUTE_RCP_TRACE["topic"]: dict(TRACE_EVENT)})
        matched = rcp.trace(ros, {"request_id": "req-1"})
        self.assertTrue(matched["matched_request_id"])
        mismatched = rcp.trace(ros, {"request_id": "req-2"})
        self.assertFalse(mismatched["matched_request_id"])
        self.assertIn("request_id", mismatched["note"])
        # trace 只是快照：不匹配不代表任务失败，更不许写 completed_signal
        self.assertEqual(mismatched["completion"], "observation_only")

    def test_trace_timeout_override(self):
        ros = FakeRos(samples={rcp.ROUTE_RCP_TRACE["topic"]: dict(TRACE_EVENT)})
        rcp.trace(ros, {"timeout_ms": 2000})
        self.assertEqual(ros.sample_calls[0]["timeout"], 2.0)

    def test_trace_invalid_payload_json_is_kept_raw(self):
        event = dict(TRACE_EVENT)
        event["payload_json"] = "{not json"
        ros = FakeRos(samples={rcp.ROUTE_RCP_TRACE["topic"]: event})
        result = rcp.trace(ros, {})
        self.assertIsNone(result["payload"])
        self.assertEqual(result["payload_json"], "{not json")
        self.assertIn("不是合法 JSON", result["note"])

    def test_trace_timeout_is_explicit_and_not_a_failure(self):
        error = VbotError(
            Code.AGENT_TIMEOUT, "在 5.0s 内未收到 /rcp/trace 的样本", stage=Stage.SERVICE_CALL
        )
        ros = FakeRos(error=error)
        caught = self.assert_vbot_error(Code.AGENT_TIMEOUT, rcp.trace, ros, {})
        self.assertEqual(exit_code_for(caught), 124)
        self.assertEqual(caught.stage, Stage.SERVICE_CALL)
        self.assertIn("/rcp/trace", caught.message)
        self.assertIn("不代表任务没有执行", caught.message)
        self.assertIn("不能替代 action 终态", caught.message)
        self.assertEqual(caught.detail["timeout_s"], 5.0)

    def test_trace_non_timeout_errors_are_not_rewritten(self):
        error = VbotError(
            Code.PROTOCOL_ERROR, "样本字段缺失", stage=Stage.PROTOCOL
        )
        ros = FakeRos(error=error)
        caught = self.assert_vbot_error(Code.PROTOCOL_ERROR, rcp.trace, ros, {})
        self.assertEqual(caught.message, "样本字段缺失")

    def test_trace_bad_sample_shape_is_protocol_error(self):
        ros = FakeRos(samples={rcp.ROUTE_RCP_TRACE["topic"]: ["not", "a", "dict"]})
        self.assert_vbot_error(Code.PROTOCOL_ERROR, rcp.trace, ros, {})
        ros = FakeRos(samples={rcp.ROUTE_RCP_TRACE["topic"]: dict(TRACE_EVENT)})
        ros.wait_sample = lambda *args, **kwargs: {"sample": None}
        self.assert_vbot_error(Code.PROTOCOL_ERROR, rcp.trace, ros, {})


# ---------------------------------------------------------------------------
# rcp.run 分发、常量与 rclpy 缺失
# ---------------------------------------------------------------------------


class RunDispatchTests(RcpTestBase):
    def test_run_dispatches_explicit_action(self):
        client = FakeActionClient()
        result = rcp.run(
            None,
            {"action": "preset", "preset": "actions/WAVE.json"},
            action_client=client,
        )
        self.assertEqual(result["action"], "rcp_preset")
        result = rcp.run(None, {"action": "dag", "dag": WAIT_SEQUENCE}, action_client=client)
        self.assertEqual(result["action"], "rcp_dag")

    def test_run_infers_action_from_arguments(self):
        client = FakeActionClient()
        self.assertEqual(
            rcp.run(None, {"preset": "actions/WAVE.json"}, action_client=client)["action"],
            "rcp_preset",
        )
        self.assertEqual(
            rcp.run(None, {"dag": WAIT_SEQUENCE}, action_client=client)["action"],
            "rcp_dag",
        )
        self.assertEqual(
            rcp.run(None, {"nodes": WAIT_SEQUENCE["nodes"], "task_id": "t"}, action_client=client)[
                "action"
            ],
            "rcp_dag",
        )

    def test_run_infers_cancel_and_trace(self):
        client = FakeActionClient(cancel=cancel_outcome(active_goal=False))
        self.assert_vbot_error(
            Code.PRECONDITION_FAILED, rcp.run, None, {"cancel": True}, action_client=client
        )
        self.assertEqual(len(client.cancel_calls), 1)
        ros = FakeRos(samples={rcp.ROUTE_RCP_TRACE["topic"]: dict(TRACE_EVENT)})
        self.assertEqual(rcp.run(ros, {"trace": True})["action"], "rcp_trace")

    def test_run_rejects_ambiguous_or_unknown(self):
        client = FakeActionClient()
        error = self.assert_vbot_error(
            Code.BAD_REQUEST,
            rcp.run,
            None,
            {"preset": "actions/WAVE.json", "dag": WAIT_SEQUENCE},
            action_client=client,
        )
        self.assertIn("同时含", error.message)
        error = self.assert_vbot_error(
            Code.BAD_REQUEST,
            rcp.run,
            None,
            {"action": "dance"},
            action_client=client,
        )
        self.assertIn("dance", error.message)
        error = self.assert_vbot_error(
            Code.BAD_REQUEST, rcp.run, None, {}, action_client=client
        )
        self.assertIn("无法判断", error.message)
        self.assertEqual(client.submit_calls, [])


class ContractTests(RcpTestBase):
    def test_route_constants_match_routes_json(self):
        self.assertEqual(rcp.ROUTE_RCP_EXECUTE_TASK["name"], "/rcp/execute_task")
        self.assertEqual(
            rcp.ROUTE_RCP_EXECUTE_TASK["type"], "aorta_msgs/action/ExecuteTask"
        )
        self.assertEqual(
            rcp.ROUTE_RCP_EXECUTE_TASK["qos"],
            {
                "reliability": "reliable",
                "durability": "volatile",
                "history": "keep_last",
                "depth": 4,
            },
        )
        self.assertEqual(rcp.ROUTE_RCP_TRACE["topic"], "/rcp/trace")
        self.assertEqual(rcp.ROUTE_RCP_TRACE["type"], "function_msgs/msg/TraceEvent")
        self.assertEqual(rcp.ROUTE_RCP_TRACE["qos"]["depth"], 10)
        self.assertEqual(rcp.ROUTE_RCP_TRACE["qos"]["durability"], "transient_local")

    def test_schema_enum_transcriptions(self):
        self.assertEqual(rcp.INPUT_TYPE, {"NONE": 0, "DAG_SPEC": 1, "DAG_PRESET_REF": 2})
        # 13 个命令类型 + COMMAND_TYPE_NONE（DagNode.msg:18-32）
        self.assertEqual(len(rcp.COMMAND_TYPES), 14)
        self.assertIn("NONE", rcp.COMMAND_TYPES)
        self.assertEqual(rcp.COMMAND_TYPES["SLEEP_COMMAND"], 11)
        self.assertEqual(rcp.COMMAND_TYPES["BARRIER_COMMAND"], 1)
        self.assertEqual(len(set(rcp.COMMAND_FIELDS.values())), 14)
        self.assertEqual(
            rcp.COMMAND_FIELDS["SLEEP_COMMAND"], "command_sleep_command"
        )
        self.assertEqual(rcp.NODE_LIFECYCLE["BARRIER"], 3)
        self.assertEqual(rcp.RESOURCE_ID["AUDIO_OUT"], 5)
        self.assertEqual(rcp.ERROR_CATEGORY[0], "NONE")
        self.assertEqual(rcp.ERROR_CATEGORY[rcp.CANCELLED_BY_USER], "CANCELLED_BY_USER")
        self.assertEqual(rcp.EVENT_TYPES[2], "TASK_COMPLETED")
        self.assertEqual(rcp.EVENT_TYPES[12], "TASK_SERVICE_ACCEPTED")
        for command in rcp.SUPPORTED_COMMANDS:
            self.assertIn(command, rcp.COMMAND_TYPES)
            self.assertIn(command, rcp.COMMAND_PAYLOAD_FIELDS)

    def test_completion_values_follow_decision_b6(self):
        self.assertEqual(
            set(rcp.COMPLETION_VALUES),
            {"observation_only", "commanded_only", "action_continues", "completed_signal"},
        )

    def test_goal_status_name_never_guessed(self):
        self.assertIsNone(rcp.goal_status_name(None))
        # 无 rclpy 时推导不出名称，只能保留 status_code；有 rclpy 时必须对上 ROS 常量。
        self.assertIn(rcp.goal_status_name(4), (None, "SUCCEEDED", "CANCELED"))

    def test_action_client_without_rclpy_reports_rclpy_unavailable(self):
        error = self.assert_vbot_error(Code.RCLPY_UNAVAILABLE, rcp.RcpActionClient)
        self.assertEqual(error.stage, Stage.DEVICE_ENV)
        self.assertEqual(exit_code_for(error), 7)
        self.assertIn("action_client", error.hint)

    def test_fake_ros_is_untouched_by_action_paths(self):
        ros = FakeRos(samples={})
        rcp.preset(
            ros, {"preset": "actions/WAVE.json"}, action_client=FakeActionClient()
        )
        rcp.dag(ros, {"dag": WAIT_SEQUENCE}, action_client=FakeActionClient())
        rcp.cancel(ros, {}, action_client=FakeActionClient())
        self.assertEqual(ros.sample_calls, [])


if __name__ == "__main__":
    unittest.main()
