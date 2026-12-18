"""
Offer the robot's skills to Claude as tools, using the Model Context Protocol over stdio.

`claude -p` starts this itself (see robot_agent.py). Messages are one JSON object per line.
"""
import json
import os
import sys

import rclpy

MAX_MOVES = 60  # per session, so that a confused plan cannot keep the arm going

NUMBER = {'type': 'number'}
TOOLS = [
    {'name': 'look',
     'description': 'Report every object, its x, y position in metres and whether the '
                    'gripper holds something. Call this first, and again to check results.',
     'inputSchema': {'type': 'object', 'properties': {}}},
    {'name': 'pick',
     'description': 'Pick up an object from the table or the tray.',
     'inputSchema': {'type': 'object', 'required': ['name'],
                     'properties': {'name': {'type': 'string',
                                             'enum': ['red_cube', 'blue_cube']}}}},
    {'name': 'place',
     'description': 'Put the held object down with its centre at x, y (metres).',
     'inputSchema': {'type': 'object', 'required': ['x', 'y'],
                     'properties': {'x': NUMBER, 'y': NUMBER}}},
    {'name': 'go_home',
     'description': 'Move the arm to its ready pose.',
     'inputSchema': {'type': 'object', 'properties': {}}},
]


def main():
    # stdout carries the protocol, so send everything else (ROS logs too) to stderr
    protocol = os.fdopen(os.dup(1), 'w')
    os.dup2(2, 1)

    skills = None
    moves = 0

    def call(name, arguments):
        nonlocal skills, moves
        if skills is None:
            from panda_bringup.robot_skills import RobotSkills
            rclpy.init()
            skills = RobotSkills()
        if name != 'look':
            moves += 1
            if moves > MAX_MOVES:
                return 'Move limit reached. Tell the user to restart robot_agent'
        if name == 'look':
            return skills.look()
        if name == 'pick':
            return skills.pick(arguments['name'])
        if name == 'place':
            return skills.place(float(arguments['x']), float(arguments['y']))
        if name == 'go_home':
            return skills.go_home()
        raise ValueError(f'unknown tool {name}')

    for line in sys.stdin:
        request = json.loads(line)
        if 'id' not in request:
            continue  # a notification, nothing to answer
        method = request.get('method')
        reply = {'jsonrpc': '2.0', 'id': request['id']}
        if method == 'initialize':
            reply['result'] = {
                'protocolVersion': request['params']['protocolVersion'],
                'capabilities': {'tools': {}},
                'serverInfo': {'name': 'robot', 'version': '1.0'}}
        elif method == 'tools/list':
            reply['result'] = {'tools': TOOLS}
        elif method == 'tools/call':
            try:
                params = request['params']
                result = call(params['name'], params.get('arguments', {}))
                text = result if isinstance(result, str) else json.dumps(result)
                reply['result'] = {'content': [{'type': 'text', 'text': text}]}
            except Exception as error:  # report it to Claude instead of dying
                reply['result'] = {'content': [{'type': 'text', 'text': f'Error: {error}'}],
                                   'isError': True}
        elif method == 'ping':
            reply['result'] = {}
        else:
            reply['error'] = {'code': -32601, 'message': f'Unknown method {method}'}
        protocol.write(json.dumps(reply) + '\n')
        protocol.flush()


if __name__ == '__main__':
    main()
