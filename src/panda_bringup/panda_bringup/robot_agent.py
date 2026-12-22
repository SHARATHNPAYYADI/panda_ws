"""
Tell the robot what to do in plain English.

Claude (through `claude -p`) works step by step: it looks, moves a cube, looks again, and
carries on until the request is done. Its only tools are the skills in robot_mcp.py.

    ros2 run panda_bringup robot_agent "swap the two cubes"
    ros2 run panda_bringup robot_agent            # a conversation: asks again and again

ROBOT_AGENT_MODEL chooses the model (default: sonnet).
"""
import json
import os
import subprocess
import sys
import tempfile

from panda_bringup.move_demo import TRAY_INNER, TRAY_X, TRAY_Y
from rclpy.utilities import remove_ros_args

MODEL = os.environ.get('ROBOT_AGENT_MODEL', 'sonnet')

SYSTEM_PROMPT = f"""You control a real-time simulated robot arm that moves 4 cm cubes on a table.
Coordinates are metres from the robot base: +x is away from the robot, +y is to the robot's left.
A tray, {TRAY_INNER} m square inside, is centred at x={TRAY_X}, y={TRAY_Y}. To put two cubes in
it, use x={TRAY_X - 0.04:.2f} and x={TRAY_X + 0.04:.2f} with y={TRAY_Y}.
Use only your tools. Call look first. After moving things, call look to check the result.
If a tool refuses or fails, read why and try another way, but do not repeat the same call.
You cannot stack cubes or do anything your tools do not offer; say so instead of improvising.
If a request is unclear enough that a wrong guess would matter, ask before moving anything.
Never finish a reply while still holding a cube: if you cannot put it where asked, put it
back where it came from and then explain.
Finish with one or two sentences saying what you did and anything that did not work."""


def start_claude(folder):
    """Start one Claude session in an empty folder, so that no project files are read."""
    # Use the claude.ai subscription login: with these set, calls are billed elsewhere
    env = {key: value for key, value in os.environ.items()
           if key not in ('ANTHROPIC_API_KEY', 'ANTHROPIC_AUTH_TOKEN', 'ANTHROPIC_BASE_URL',
                          'CLAUDE_CODE_USE_BEDROCK', 'CLAUDE_CODE_USE_VERTEX',
                          'CLAUDE_CODE_USE_FOUNDRY', 'CLAUDECODE')}
    server = {'command': sys.executable, 'args': ['-m', 'panda_bringup.robot_mcp']}
    tools = [f'mcp__robot__{name}' for name in ('look', 'pick', 'place', 'go_home')]
    args = ['claude', '-p', '--model', MODEL, '--system-prompt', SYSTEM_PROMPT,
            '--tools', '', '--mcp-config', json.dumps({'mcpServers': {'robot': server}}),
            '--strict-mcp-config', '--allowedTools', ','.join(tools),
            '--disable-slash-commands', '--setting-sources', '', '--no-session-persistence',
            '--input-format', 'stream-json', '--output-format', 'stream-json', '--verbose']
    return subprocess.Popen(
        args, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, env=env, cwd=folder)


def send(claude, request):
    """Give Claude the next request."""
    message = {'type': 'user', 'message': {'role': 'user', 'content': request}}
    try:
        claude.stdin.write(json.dumps(message) + '\n')
        claude.stdin.flush()
    except BrokenPipeError:
        pass  # it has exited, which reading its output finds out


def describe(event):
    """
    Pick out what is worth showing from a stream-json event.

    Returns a list of (kind, text), where kind is 'claude', 'call', 'result' or 'error'.
    """
    lines = []
    if event.get('type') in ('assistant', 'user'):
        for block in event['message']['content']:
            if not isinstance(block, dict):
                continue
            if block.get('type') == 'text' and block['text'].strip():
                lines.append(('claude', block['text'].strip()))
            elif block.get('type') == 'tool_use':
                name = block['name'].split('__')[-1]
                lines.append(('call', f'{name} {json.dumps(block["input"])}'))
            elif block.get('type') == 'tool_result':
                content = block.get('content')
                if isinstance(content, list):
                    content = ' '.join(part.get('text', '') for part in content)
                lines.append(('result', str(content)))
    if event.get('type') == 'result' and event.get('is_error'):
        lines.append(('error', str(event.get('result'))))
    return lines


def ask(claude, request):
    """Carry out one request, printing what Claude does. False if it did not finish."""
    send(claude, request)
    prefix = {'claude': 'Claude: ', 'call': '  -> ', 'result': '     ', 'error': 'Error: '}
    for line in claude.stdout:
        event = json.loads(line)
        for kind, text in describe(event):
            print(prefix[kind] + text, flush=True)
        if event.get('type') == 'result':
            return not event.get('is_error')
    print(f'claude -p stopped without finishing (exit code {claude.wait()})')
    return False


def converse(claude, command):
    """Pass the command, or else whatever is typed, to Claude. False if it did not finish."""
    ok = True
    try:
        if command:
            ok = ask(claude, command)
        while not command and claude.poll() is None:
            request = input('\nWhat should the robot do? (empty to quit) ').strip()
            if not request:
                break
            ok = ask(claude, request)
        claude.stdin.close()
    except (EOFError, KeyboardInterrupt):
        claude.terminate()
    claude.wait()
    return ok


def main():
    command = ' '.join(remove_ros_args(sys.argv)[1:])
    with tempfile.TemporaryDirectory() as folder:
        ok = converse(start_claude(folder), command)
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
