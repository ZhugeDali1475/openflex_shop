#!/usr/bin/env python3
"""Stage 8.6 D3: RoboBrain2.5 natural-language -> registered skill call.

RoboBrain2.5 is used here for **decomposition only**: it maps one Chinese
delivery instruction onto exactly one registered model-facing skill call.  It is
never allowed to emit a pose, a velocity, a path, a slot coordinate, a
``request_id``/``timeout_sec`` or the simulator ``object_id`` -- those arguments
are host-managed and are not even advertised.  The returned call is validated by
the same ROS-free contract the live v9 adapter uses
(``openflex_roboos_bridge.search_and_pick_result.validate_skill_call``), so a
non-registered or coordinate-leaking emission is rejected, named and counted.

ROS-free and MuJoCo-free: it only talks to the local OpenAI-compatible
llama-server that hosts the GGUF model.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import time
import urllib.error
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'openflex_ws/src/openflex_thesis/openflex_roboos_bridge'))

from openflex_roboos_bridge.search_and_pick_result import (  # noqa: E402
    MODEL_FACING_TOOLS,
    SearchAndPickContractError,
    model_facing_tool_schemas,
    validate_skill_call,
)

MODEL = 'robobrain2.5-4b-gguf'

DESCRIPTIONS = {
    'get_robot_state': '读取 OpenFlex 当前真实 ROS 状态，不移动机器人。',
    'observe_scene': '读取头部相机实时图像与独立标记的仿真 Oracle 目标数据，不移动机器人。',
    'navigate_to_target': '在隔离仿真中导航到登记站点（pickup_zone / delivery_zone）。禁止自由坐标。',
    'grasp_object': '凭实时 RGB-D 视觉身份抓取一件已登记商品；禁止传仿真 object_id。',
    'place_to_affordance': '把已抓稳的商品放到登记交付台（delivery_zone）。',
    'search_and_pick': '按自然语言查询用头部相机图像消歧，唯一可见目标才抓取；空位/遮挡/错类/多义一律安全结束。',
}

SYSTEM_PROMPT = '''你是 OpenFlex 隔离仿真的自然语言前端，只负责把用户的中文取送指令分解为**恰一个**
已登记技能调用，供技能层执行。你在任何情况下都不得输出位姿、速度、坐标、路径、槽位编号、
控制器或调试句柄；也不得输出 request_id、timeout_sec 或仿真 object_id —— 这些参数由宿主创建，
根本不在你的工具定义里。不要在文本里编造成功、对象或目的地。
选择最贴合任务的那一个工具并给出它的已登记参数：
- 目标位置未确认时，优先 search_and_pick(query=非空中文查询, color∈已登记颜色)。
- 约束：只选择一个工具；只填该工具 schema 里声明的字段。'''

USER_TEMPLATE = '用户任务：{task}'


def _http_json(url: str, payload: dict, timeout: float) -> dict:
    request = urllib.request.Request(
        url, data=json.dumps(payload).encode(), method='POST',
        headers={'Content-Type': 'application/json'})
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    with opener.open(request, timeout=timeout) as response:
        return json.loads(response.read().decode())


def _tool_declarations():
    schemas = model_facing_tool_schemas()
    tools = []
    for name in MODEL_FACING_TOOLS:
        tools.append({'type': 'function', 'function': {
            'name': name, 'description': DESCRIPTIONS[name],
            'parameters': schemas[name]}})
    return tools


def build_request(task: str) -> dict:
    return {
        'model': MODEL,
        'messages': [
            {'role': 'system', 'content': SYSTEM_PROMPT},
            {'role': 'user', 'content': USER_TEMPLATE.format(task=task)},
        ],
        'tools': _tool_declarations(),
        'tool_choice': 'required',
        'parallel_tool_calls': False,
        'temperature': 0.0,
        'top_p': 1.0,
        'n': 1,
        'max_tokens': 256,
        'stream': False,
    }


def extract_skill_call(response: dict) -> tuple:
    choices = response.get('choices') or []
    if not choices:
        raise SearchAndPickContractError('model returned no choice')
    message = choices[0].get('message') or {}
    calls = message.get('tool_calls') or []
    if len(calls) != 1:
        raise SearchAndPickContractError(
            f'model must emit exactly one skill call, got {len(calls)}')
    function = calls[0].get('function') or {}
    name = function.get('name')
    raw_arguments = function.get('arguments')
    if isinstance(raw_arguments, str):
        try:
            arguments = json.loads(raw_arguments or '{}')
        except ValueError as error:
            raise SearchAndPickContractError(
                f'model arguments are not JSON: {error}') from error
    elif isinstance(raw_arguments, dict):
        arguments = raw_arguments
    else:
        raise SearchAndPickContractError('model returned no skill arguments')
    return name, arguments


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--task', default='请把货架上的红色商品取下来，送到交付台并放稳。')
    parser.add_argument('--base-url', default='http://127.0.0.1:4567/v1')
    parser.add_argument('--timeout', type=float, default=180.0)
    parser.add_argument('--attempts', type=int, default=3,
                        help='bounded re-prompts; every attempt is recorded')
    parser.add_argument('--require', default='search_and_pick',
                        help='the single skill call the happy path requires')
    parser.add_argument('--output', type=Path, required=True)
    arguments = parser.parse_args()

    report = {
        'scope': 'd3_nl_decomposition_only_NOT_PHYSICAL',
        'physical_verification': False,
        'task': arguments.task,
        'model': MODEL,
        'base_url': arguments.base_url,
        'attempts_allowed': max(1, int(arguments.attempts)),
        'attempts': [],
        'request': None, 'response': None,
        'skill_call': None, 'validated': False,
        'failure': None,
        'satisfies_required_skill': False,
    }
    started = time.monotonic()
    request_payload = build_request(arguments.task)
    report['request'] = request_payload
    for attempt in range(max(1, int(arguments.attempts))):
        attempt_record = {'attempt': attempt + 1}
        try:
            response = _http_json(arguments.base_url + '/chat/completions',
                                  request_payload, arguments.timeout)
            attempt_record['response_sha256'] = hashlib.sha256(
                json.dumps(response, sort_keys=True).encode()).hexdigest()
            name, skill_arguments = extract_skill_call(response)
            validate_skill_call(name, skill_arguments)
            attempt_record['skill_call'] = {'name': name, 'arguments': skill_arguments}
            attempt_record['validated'] = True
            attempt_record['is_required_skill'] = (name == arguments.require)
            report['attempts'].append(attempt_record)
            if report['response'] is None:
                report['response'] = response
                report['skill_call'] = attempt_record['skill_call']
                report['validated'] = True
                report['satisfies_required_skill'] = attempt_record['is_required_skill']
            if attempt_record['is_required_skill']:
                # The required decomposition succeeded; keep the latest valid
                # call as the authoritative one.
                report['response'] = response
                report['skill_call'] = attempt_record['skill_call']
                report['validated'] = True
                report['satisfies_required_skill'] = True
                report['failure'] = None
                break
            report['failure'] = (f'decomposed into {name}, expected {arguments.require}')
        except (SearchAndPickContractError, ValueError, urllib.error.URLError, OSError,
                json.JSONDecodeError) as error:
            attempt_record['failure'] = f'{type(error).__name__}: {error}'
            report['attempts'].append(attempt_record)
            report['failure'] = attempt_record['failure']
    report['elapsed_seconds'] = time.monotonic() - started
    report['response_sha256'] = hashlib.sha256(
        json.dumps(report['response'], sort_keys=True).encode()).hexdigest()
    output = arguments.output.expanduser().resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + '\n')
    print(json.dumps({'skill_call': report['skill_call'], 'validated': report['validated'],
                      'satisfies_required_skill': report['satisfies_required_skill'],
                      'failure': report['failure'], 'output': str(output)}, ensure_ascii=False))
    return 0 if report['satisfies_required_skill'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
