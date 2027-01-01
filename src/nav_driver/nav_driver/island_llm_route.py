"""Ask Qwen for an Island V0.6 route and validate it against the directed map."""

import argparse
import json
import os
from pathlib import Path
import sys
from urllib.error import HTTPError, URLError
from urllib.parse import urlsplit
from urllib.request import HTTPRedirectHandler, Request, build_opener

from .island_map import FRAME
from .island_route import load_planner


CONFIG_FILE = Path('.nav_driver_llm.json')
DEFAULT_MODEL = 'qwen3.7-plus'
CONFIG_KEYS = {'start', 'goal', 'model', 'base_url', 'api_key', 'preference', 'output',
               'vlm_model', 'vlm_output'}


def load_config(path):
    try:
        value = json.loads((path or CONFIG_FILE).expanduser().read_text(encoding='utf-8'))
    except FileNotFoundError:
        if path is not None:
            raise
        return {}
    if (not isinstance(value, dict) or value.keys() - CONFIG_KEYS
            or any(not isinstance(item, str) for item in value.values())):
        raise ValueError('本地配置包含未知字段或非字符串值')
    return value


PROMPT = """你在为 Island V0.6 的 Gazebo 仿真规划全局路线。输入是有向车道图。
从 start_lanes 中选一条车道出发，最后到达 goal_lanes 中的一条车道。
connections 的每条记录格式为 [目标车道, 路口编号, 动作]。只沿给出的连接前进。
lane_rules 以车道编号为键，列出每条车道的允许方向。+1 沿 reference_axis_from_to 的顺序，
-1 反向。双向通行也要选定方向，路段间只按 connections 的许可动作衔接。
blocked_connections 的每条记录格式为 [目标车道, 路口编号, 动作, 状态]。
禁止使用 forbidden 和 unreviewed 的连接。逐条原样复制所选连接的路口、动作和目标车道。
在可行路线中尽量满足 preference。距离按起终车道到对应接入口的开销和相邻车道各半长度计算。
只返回一个 JSON 对象，字段为 start_lane 和 steps。steps 的每一项包含
junction、action、to_lane 三个字符串。如果起终点在同一条有向车道的中点，steps 可以为空。
示例格式（编号为占位符）：
{"start_lane":"entry:+1","steps":[{"junction":"junction","action":"right","to_lane":"exit:-1"}]}
"""


def lane_name(lane):
    return f'{lane[0]}:{lane[1]:+d}'


def reachable(edges, starts):
    visited = set(starts)
    pending = list(visited)
    while pending:
        for neighbor in edges.get(pending.pop(), ()):
            if neighbor not in visited:
                visited.add(neighbor)
                pending.append(neighbor)
    return visited


def route_context(planner, start, goal, preference, *, start_lane=None, goal_lane=None):
    starts = planner.endpoint(start, 'outgoing')
    goals = planner.endpoint(goal, 'incoming')
    if start_lane is not None:
        starts = {lane: cost for lane, cost in starts.items() if lane_name(lane) == start_lane}
        if not starts:
            raise ValueError(f'{start} 没有指定的驶出方向 {start_lane}')
    if goal_lane is not None:
        goals = {lane: cost for lane, cost in goals.items() if lane_name(lane) == goal_lane}
        if not goals:
            raise ValueError(f'{goal} 没有指定的驶入方向 {goal_lane}')
    forward = {lane: [target for target, _ in links] for lane, links in planner.transitions.items()}
    reverse = {}
    for lane, targets in forward.items():
        for target in targets:
            reverse.setdefault(target, []).append(lane)
    usable = reachable(forward, starts) & reachable(reverse, goals)
    if not usable:
        raise ValueError(f'{start} 到 {goal} 没有符合通行规则的连接')
    included_lanes = {ident for ident, _ in usable}
    blocked = {}
    for lane in sorted(usable):
        rules = [[lane_name(target), junction, action, status]
                 for target, junction, action, status in planner.blocked_transitions.get(lane, ())
                 if target[0] in included_lanes]
        if rules:
            blocked[lane_name(lane)] = rules
    return {
        'frame_id': FRAME, 'start': start, 'goal': goal, 'preference': preference,
        'start_lanes': {lane_name(lane): round(cost, 2) for lane, cost in starts.items() if lane in usable},
        'goal_lanes': {lane_name(lane): round(cost, 2) for lane, cost in goals.items() if lane in usable},
        'lane_length_m': {lane_name(lane): round(planner.lengths[lane], 2) for lane in sorted(usable)},
        'lane_rules': {ident: planner.lane_rules[ident] for ident in sorted(included_lanes)},
        'connections': {
            lane_name(lane): [[lane_name(target), move['junction'], move['action']]
                              for target, move in planner.transitions.get(lane, ()) if target in usable]
            for lane in sorted(usable)
        },
        'blocked_connections': blocked,
    }


def validate_answer(planner, start, goal, answer, *, context=None):
    if (not isinstance(answer, dict) or set(answer) != {'start_lane', 'steps'}
            or not isinstance(answer['start_lane'], str) or not isinstance(answer['steps'], list)):
        raise ValueError('模型路线须包含字符串 start_lane 和数组 steps')

    entries = {lane_name(lane): lane for lane in planner.lengths}
    current = entries.get(answer['start_lane'])
    starts = planner.endpoint(start, 'outgoing')
    goals = planner.endpoint(goal, 'incoming')
    if current not in starts or (context and answer['start_lane'] not in context['start_lanes']):
        raise ValueError('模型选择的起始车道方向与起点不匹配')
    distance = starts[current]
    lanes = [{'id': current[0], 'axis_direction': current[1]}]
    actions = []
    for index, step in enumerate(answer['steps'], 1):
        if (not isinstance(step, dict) or set(step) != {'junction', 'action', 'to_lane'}
                or not all(isinstance(value, str) for value in step.values())):
            raise ValueError(f'第 {index} 步的路口、动作或目标车道字段无效')
        target = entries.get(step['to_lane'])
        match = next((move for lane, move in planner.transitions.get(current, ())
                      if lane == target and move['junction'] == step['junction']
                      and move['action'] == step['action']), None)
        if match is None:
            suffix = ''
            if context is not None:
                options = context['connections'].get(lane_name(current), [])
                suffix = f'，当前车道 {lane_name(current)} 的可选连接为 {json.dumps(options, ensure_ascii=False)}'
            raise ValueError(f'第 {index} 步与地图的车道方向、路口连接或转向裁断不符{suffix}')
        distance += planner.edge_cost(current, target)
        actions.append(match)
        lanes.append({'id': target[0], 'axis_direction': target[1]})
        current = target

    if current not in goals or (context and lane_name(current) not in context['goal_lanes']):
        raise ValueError('模型最后一条车道未接到指定终点')
    return {
        'frame_id': FRAME, 'start': start, 'goal': goal,
        'road_distance_m': round(distance + goals[current], 3), 'lanes': lanes, 'actions': actions,
    }


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


def request_route(messages, model, base_url, key):
    base_url = base_url.strip().rstrip('/')
    url = urlsplit(base_url)
    if (url.scheme != 'https' or not url.hostname or url.username or url.password
            or url.query or url.fragment or not url.path.endswith('/compatible-mode/v1')):
        raise ValueError('Base URL 必须是以 /compatible-mode/v1 结尾的 HTTPS 兼容地址')
    body = {
        'model': model, 'enable_thinking': False, 'temperature': 0,
        'response_format': {'type': 'json_object'}, 'messages': messages,
    }
    request = Request(base_url + '/chat/completions',
                      data=json.dumps(body, ensure_ascii=False).encode('utf-8'),
                      headers={'Authorization': f'Bearer {key}', 'Content-Type': 'application/json'})
    with build_opener(NoRedirect()).open(request, timeout=90) as response:
        result = json.load(response)
    try:
        choice = result['choices'][0]
        reason = choice['finish_reason']
        content = choice['message']['content']
    except (TypeError, KeyError, IndexError) as exc:
        raise ValueError('API 响应缺少完整的模型消息') from exc
    if reason != 'stop' or not isinstance(content, str):
        raise ValueError('模型未完整返回路线')
    try:
        return json.loads(content)
    except json.JSONDecodeError as exc:
        raise ValueError('模型输出无法解析为 JSON') from exc


def run_cli(*, visual=False):
    parser = argparse.ArgumentParser(description='Use Qwen VL to plan an island route.' if visual else __doc__)
    parser.add_argument('start', nargs='?', help='起点车道、路口或停车区编号')
    parser.add_argument('goal', nargs='?', help='终点车道、路口或停车区编号')
    parser.add_argument('--config', type=Path, help=f'本地配置文件，默认读取 {CONFIG_FILE}')
    parser.add_argument('--model')
    parser.add_argument('--base-url')
    parser.add_argument('--preference')
    parser.add_argument('--map', type=Path)
    parser.add_argument('--reviews', type=Path)
    parser.add_argument('--output', type=Path, help='保存通过校验的路线 JSON')
    parser.add_argument('--dry-run', action='store_true', help='生成本地提示词和路网，不调用 API')
    if visual:
        parser.add_argument('--start-lane', help='指定起点的驶出车道和方向，例如 M04:1/L1:-1')
        parser.add_argument('--goal-lane', help='指定终点的驶入车道和方向，例如 M05:1/L2:+1')
        parser.add_argument('--repair', action='store_true', help='模型首答违反路网时，带校验反馈重试一次')
    args = parser.parse_args()
    try:
        config = load_config(args.config)
        start = args.start or config.get('start')
        goal = args.goal or config.get('goal')
        if not start or not goal:
            raise ValueError('请在本地配置中填写 start、goal，或在命令中传入起终点')
        model = args.model or config.get('vlm_model' if visual else 'model') or DEFAULT_MODEL
        preference = args.preference or config.get('preference') or '优先缩短道路距离，距离相近时减少转弯'
        configured_output = config.get('vlm_output' if visual else 'output')
        output_path = args.output or (Path(configured_output) if configured_output else None)
        if visual and output_path is None:
            output_path = Path('log/island-drive/vlm-route.json')
        if output_path is not None:
            output_path = output_path.expanduser()
            if output_path.resolve() == (args.config or CONFIG_FILE).expanduser().resolve():
                raise ValueError('路线输出路径不能与本地配置文件相同')
        data, planner = load_planner(args.map, args.reviews)
        if start == goal and start in planner.areas:
            raise ValueError('请选择不同的起终区域')
        context = route_context(planner, start, goal, preference,
                                start_lane=getattr(args, 'start_lane', None),
                                goal_lane=getattr(args, 'goal_lane', None))
        messages = [
            {'role': 'system', 'content': PROMPT},
            {'role': 'user', 'content': json.dumps(context, ensure_ascii=False, separators=(',', ':'))},
        ]
        if visual:
            from .island_vlm_route import VISION_GUIDE, Overview, vision_messages

            overview = Overview(data, context, output_path)
            overview.render()
            print(f'已生成输入总览图：{overview.input_path}', file=sys.stderr)
            if args.dry_run:
                messages[0]['content'] += '\n' + VISION_GUIDE
            else:
                messages = vision_messages(PROMPT, messages[1]['content'], overview.input_path)
        if args.dry_run:
            payload = {'model': model, 'messages': messages}
            if visual:
                payload['overview_image'] = str(overview.input_path)
            print(json.dumps(payload, ensure_ascii=False, indent=2))
            return 0
        key = config.get('api_key', '').strip() or os.environ.get('DASHSCOPE_API_KEY', '').strip()
        base_url = args.base_url or config.get('base_url') or os.environ.get('DASHSCOPE_BASE_URL', '')
        if not key or not base_url.strip():
            raise ValueError(f'请在 {args.config or CONFIG_FILE} 填写 api_key 和 base_url，或设置百炼环境变量')
        answer = request_route(messages, model, base_url, key)
        if visual:
            overview.save_answers([answer])
        try:
            result = validate_answer(planner, start, goal, answer, context=context if visual else None)
        except ValueError as error:
            if not visual or not args.repair:
                raise
            print(f'首答未通过检查，带反馈重试一次：{error}', file=sys.stderr)
            feedback = [
                {'role': 'assistant', 'content': json.dumps(answer, ensure_ascii=False)},
                {'role': 'user', 'content': f'路线校验失败：{error}。请按原始要求重新输出完整 JSON。'},
            ]
            repaired = request_route(messages + feedback, model, base_url, key)
            overview.save_answers([answer, repaired])
            result = validate_answer(planner, start, goal, repaired, context=context)
        result['route_source'] = {'planner': 'qwen_vl' if visual else 'qwen', 'model': model}
        if visual:
            overview.render(result)
            print(f'已保存路线预览图：{overview.preview_path}')
        output = json.dumps(result, ensure_ascii=False, indent=2) + '\n'
        if output_path:
            output_path.parent.mkdir(parents=True, exist_ok=True)
            output_path.write_text(output, encoding='utf-8')
            print(f'已保存路线：{output_path}')
        else:
            print(output, end='')
    except HTTPError as error:
        print(f'百炼 API 请求失败（HTTP {error.code}）', file=sys.stderr)
        return 1
    except URLError:
        print('连接百炼 API 失败，请检查网络和接入地址', file=sys.stderr)
        return 1
    except (OSError, KeyError, ValueError) as error:
        print(f'失败：{error}', file=sys.stderr)
        return 1
    return 0


def main():
    return run_cli()


if __name__ == '__main__':
    raise SystemExit(main())
