import math
from server import Console, JOG_STEPS
from backends.base import DEMO, Simulation


def demo_frames(tick, offset, arms):
    result = {}
    drawings = {}
    for side, state in arms.items():
        x, y, z = state["position"]
        rx, ry, rz = state["rotation"]
        left = side == 'left'
        color = '#8fddf3' if left else '#f5c285'
        base = 85 if left else 555
        px = (230 if left else 410) + x + offset + 50 * math.sin(math.radians(state['joints'][0]))
        py = 174 - .45 * y - (z - 900)
        elbow = (px + base) * .5
        gap = 5 + .19 * state['opening']
        drawings[side] = f'''<g stroke-linecap="round" stroke-linejoin="round">
          <path d="M{base} 237 L{elbow} 90 L{px} {py}" fill="none" stroke="#243035" stroke-width="42"/>
          <path d="M{base} 237 L{elbow} 90 L{px} {py}" fill="none" stroke="#dce4e4" stroke-width="28"/>
          <circle cx="{elbow}" cy="90" r="16" fill="#37434b" stroke="{color}" stroke-width="4"/>
          <g transform="translate({px} {py}) rotate({rz + ry - rx})">
          <path d="M{-gap} 51 V26 H{gap} V51" stroke="{color}" stroke-width="9" fill="none"/>
          <rect x="-17" y="0" width="34" height="30" rx="6" fill="#45545a"/>
          <circle r="15" fill="{color}" stroke="#20292e" stroke-width="5"/></g></g>'''
    for name, box in (("左臂近景", "0 54 352 198"), ("双臂全景", "0 0 640 360"), ("右臂近景", "288 54 352 198")):
        svg = f'''<svg xmlns="http://www.w3.org/2000/svg" viewBox="{box}">
        <defs><pattern id="grid" width="32" height="32" patternUnits="userSpaceOnUse">
        <path d="M32 0H0V32" fill="none" stroke="#41535d"/></pattern></defs>
        <rect width="640" height="360" fill="#253138"/>
        <path d="M0 182H640V360H0Z" fill="#43555c"/>
        <rect width="640" height="360" fill="url(#grid)"/>
        <path d="M280 217H360L345 249H295Z" fill="#df7b54"/>
        <ellipse cx="320" cy="217" rx="40" ry="10" fill="#733f33" stroke="#ffae88" stroke-width="4"/>
        {drawings['left']}{drawings['right']}
        <text x="22" y="333" fill="#dde6e9" font-family="monospace" font-size="16">DEMO / {tick:05d}</text>
        </svg>'''
        result[name] = "image/svg+xml", svg.encode()
    return result


def launch():
    console = Console(DEMO, "工作台演示")
    offset = 0
    arms = {}

    def advance(action):
        nonlocal offset
        if action:
            offset = 60 * math.sin(next(iter(action.values()))[0])

    def reset():
        nonlocal offset
        offset = 0
        for side in ("left", "right"):
            arms[side] = dict(joints=[0.] * 6, position=[0., 0., 900.],
                              rotation=[0.] * 3, opening=100)

    def jog(command):
        if command["op"]=="velocity":
            arm=arms[command["arm"]]
            for i,d in enumerate(command["delta"]):
                arm["position" if i<3 else "rotation"][i%3]+=d*1000 if i<3 else math.degrees(d)
            return
        if command["op"] == "stick":
            for side, stick in command["sticks"].items():
                distance, degrees = JOG_STEPS[stick["preset"]]
                scale = distance * 1000 if stick["kind"] == "position" else degrees
                values = arms[side][stick["kind"]]
                for axis, delta in enumerate(stick["vector"]):
                    values[axis] += scale * delta
            return
        side, kind = command["arm"], command["kind"]
        axis, direction = command["axis"], command["direction"]
        arm = arms[side]
        distance, degrees = JOG_STEPS[command["preset"]]
        if kind == "home":
            arm["joints"] = [0.] * 6
            arm["position"] = [0., 0., 900.]
            arm["rotation"] = [0.] * 3
        elif kind == "gripper":
            arm["opening"] = 100 if direction > 0 else 0
        else:
            field = "joints" if kind == "joint" else kind
            arm[field][axis] += direction * (distance * 1000 if kind == "position" else degrees)


    def capture(tick):
        from copy import deepcopy
        console.update(arms=deepcopy(arms))
        return demo_frames(tick, offset, arms)

    reset()
    with console.serve():
        try:
            console.attach(Simulation(advance, reset, capture, jog))
        except KeyboardInterrupt:
            pass
