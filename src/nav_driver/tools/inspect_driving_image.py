#!/usr/bin/env python3
"""Analyze local driving images with Alibaba Cloud Model Studio (Qwen VL)."""

import argparse
import base64
import json
import mimetypes
import os
from pathlib import Path
import sys
from urllib.error import HTTPError, URLError
from urllib.parse import urlsplit
from urllib.request import Request, urlopen


DEFAULT_PHOTOS = Path(__file__).resolve().parents[1] / 'photo'
DEFAULT_PROMPT = Path(__file__).with_name('baylands_vision_prompt.txt')
IMAGE_TYPES = {'image/png', 'image/jpeg', 'image/webp', 'image/gif'}
TEXT = {'type': 'string'}


def object_schema(**fields):
    return {
        'type': 'object', 'properties': fields, 'required': list(fields),
        'additionalProperties': False,
    }


def observations():
    return {
        'type': 'array',
        'items': object_schema(name=TEXT, position=TEXT, observation=TEXT),
    }


SCHEMA = object_schema(
    summary=TEXT,
    drivable_road=object_schema(region=TEXT, direction=TEXT, evidence=TEXT),
    lanes=object_schema(markings=TEXT, ego_lane=TEXT, visible_lane_count=TEXT),
    surroundings=observations(),
    traffic_signs=observations(),
    uncertainties={'type': 'array', 'items': TEXT},
)


def inspect_image(image, mime_type, prompt, model, key, endpoint):
    encoded = base64.b64encode(image).decode('ascii')
    fields = json.dumps(SCHEMA, ensure_ascii=False)
    body = {
        'model': model,
        'enable_thinking': False,
        'max_tokens': 1500,
        'response_format': {'type': 'json_object'},
        'messages': [{'role': 'user', 'content': [
            {'type': 'text', 'text': f'{prompt}\n按以下 JSON Schema 返回一个 JSON 对象：{fields}'},
            {'type': 'image_url', 'image_url': {'url': f'data:{mime_type};base64,{encoded}'}},
        ]}],
    }
    request = Request(endpoint, data=json.dumps(body).encode('utf-8'), headers={
        'Authorization': f'Bearer {key}', 'Content-Type': 'application/json',
    })
    with urlopen(request, timeout=90) as response:
        result = json.load(response)
    choices = result.get('choices') or []
    if not choices or choices[0].get('finish_reason') != 'stop':
        reason = choices[0].get('finish_reason') if choices else '无响应内容'
        raise ValueError(f'分析未完成（{reason}）')
    answer = json.loads(choices[0].get('message', {}).get('content') or 'null')
    if not isinstance(answer, dict) or set(answer) != set(SCHEMA['required']):
        raise ValueError('千问返回的 JSON 字段不符合场景分析格式')
    return answer


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('images', type=Path, nargs='*', help='图片；省略时读取 nav_driver/photo 下全部图片')
    parser.add_argument('--model', default='qwen3-vl-plus')
    parser.add_argument('--base-url', default=os.environ.get('DASHSCOPE_BASE_URL'))
    parser.add_argument('--prompt', type=Path, default=DEFAULT_PROMPT, help='UTF-8 提示词文件')
    parser.add_argument('--output', type=Path, help='另存 JSON 结果')
    parser.add_argument('--dry-run', action='store_true', help='检查输入并打印提示词，不请求 API')
    args = parser.parse_args()

    try:
        images = args.images or sorted(
            path for path in DEFAULT_PHOTOS.iterdir()
            if path.is_file() and mimetypes.guess_type(path.name)[0] in IMAGE_TYPES
        )
        if not images:
            raise ValueError('没有找到可识别的图片')
        if args.output and args.output.resolve() in {path.resolve() for path in [*images, args.prompt]}:
            raise ValueError('输出路径不能和输入文件相同')
        prompt = args.prompt.read_text(encoding='utf-8').strip()
        if not prompt:
            raise ValueError('提示词为空')
        key = os.environ.get('DASHSCOPE_API_KEY', '').strip()
        endpoint = ''
        if not args.dry_run:
            if not key:
                raise ValueError('请先在本地终端设置 DASHSCOPE_API_KEY')
            if not args.base_url:
                raise ValueError('请从百炼控制台复制所属业务空间的兼容接口地址，设置 DASHSCOPE_BASE_URL')
            base_url = args.base_url.strip().rstrip('/')
            url = urlsplit(base_url)
            if (url.scheme != 'https' or not url.hostname or url.username or url.password
                    or url.query or url.fragment or not url.path.endswith('/compatible-mode/v1')):
                raise ValueError('Base URL 应为 HTTPS 百炼兼容地址，以 /compatible-mode/v1 结尾')
            endpoint = base_url + '/chat/completions'

        results = []
        for path in images:
            mime_type = mimetypes.guess_type(path.name)[0]
            if mime_type not in IMAGE_TYPES:
                raise ValueError(f'{path}：只支持 PNG、JPG、WEBP 或 GIF')
            image = path.read_bytes()
            if not image:
                raise ValueError(f'{path}：图片为空')
            if args.dry_run:
                print(f'{path} · {mime_type} · {len(image)} bytes · {args.model}')
            else:
                scene = inspect_image(image, mime_type, prompt, args.model, key, endpoint)
                results.append({'image': str(path), 'analysis': scene})
        if args.dry_run:
            print('\n' + prompt)
            return 0
        output = json.dumps(results[0]['analysis'] if len(results) == 1 else results,
                            ensure_ascii=False, indent=2) + '\n'
        if args.output:
            args.output.write_text(output, encoding='utf-8')
        print(output, end='')
        return 0
    except HTTPError as error:
        request_id = error.headers.get('x-request-id', '无')
        print(f'千问 API 请求失败，HTTP {error.code}，请求 ID {request_id}', file=sys.stderr)
    except (URLError, OSError, ValueError) as error:
        print(f'失败：{error}', file=sys.stderr)
    return 1


if __name__ == '__main__':
    sys.exit(main())
