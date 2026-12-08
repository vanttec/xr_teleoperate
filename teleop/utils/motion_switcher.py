# for motion switcher
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
# for loco client
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
import time

# MotionSwitcher used to switch mode between debug mode and ai mode
class MotionSwitcher:
    def __init__(self):
        self.msc = MotionSwitcherClient()
        self.msc.SetTimeout(1.0)
        self.msc.Init()

    def Enter_Debug_Mode(self):
        try:
            status, result = self.msc.CheckMode()
            while result['name']:
                self.msc.ReleaseMode()
                status, result = self.msc.CheckMode()
                time.sleep(1)
            return status, result
        except Exception as e:
            return None, None
    
    def Exit_Debug_Mode(self):
        try:
            status, result = self.msc.SelectMode(nameOrAlias='ai')
            return status, result
        except Exception as e:
            return None, None

class LocoClientWrapper:
    def __init__(self):
        self.client = LocoClient()
        self.client.SetTimeout(0.0001)
        self.client.Init()

    def Enter_Damp_Mode(self):
        self.client.Damp()

    def Damp(self):
        self.client.Damp()

    def Move(self, vx, vy, vyaw):
        # continous_move=False -> the command expires after 1 s if it is not refreshed
        self.client.Move(vx, vy, vyaw, continous_move=False)

    def StopMove(self):
        self.client.StopMove()

# Quest thumbsticks -> Unitree locomotion (Regular mode), like the Unitree remote:
# left stick = forward/back + strafe, right stick x = turn.
class JoystickLocomotion:
    def __init__(self, loco, max_vx=0.3, max_vy=0.3, max_vyaw=0.3, deadzone=0.1, damp_hold_s=0.5):
        self.loco = loco
        self.max_vx, self.max_vy, self.max_vyaw = max_vx, max_vy, max_vyaw
        self.deadzone = deadzone
        self.damp_hold_s = damp_hold_s
        self.moving = False
        self.damp_since = None
        self.cmd = (0.0, 0.0, 0.0)

    def _axis(self, v):
        # deadzone so stick drift does not make the robot walk; rescaled so it still reaches 1.0
        a = min(abs(float(v)), 1.0)
        if a < self.deadzone:
            return 0.0
        return (a - self.deadzone) / (1.0 - self.deadzone) * (1.0 if v > 0 else -1.0)

    def step(self, left_xy, right_xy, left_click, right_click, now=None):
        """Send this cycle's command. Returns True if damping was triggered (both sticks held down)."""
        now = time.time() if now is None else now
        if left_click and right_click:
            if self.damp_since is None:
                self.damp_since = now
            if now - self.damp_since >= self.damp_hold_s:
                self.loco.Damp()
                self.moving = False
                self.cmd = (0.0, 0.0, 0.0)
                return True
        else:
            self.damp_since = None

        # WebXR: stick forward / right = negative y / positive x
        self.cmd = (-self._axis(left_xy[1]) * self.max_vx,
                    -self._axis(left_xy[0]) * self.max_vy,
                    -self._axis(right_xy[0]) * self.max_vyaw)
        if any(self.cmd):
            self.loco.Move(*self.cmd)
            self.moving = True
        elif self.moving:
            # stop once when the sticks are released, then stay quiet so the Unitree remote still works
            self.loco.StopMove()
            self.moving = False
        return False

    def stop(self):
        if self.moving:
            self.loco.StopMove()
            self.moving = False
        self.cmd = (0.0, 0.0, 0.0)

if __name__ == '__main__':
    ChannelFactoryInitialize(1) # 0 for real robot, 1 for simulation
    ms = MotionSwitcher()
    status, result = ms.Enter_Debug_Mode()
    print("Enter debug mode:", status, result)
    time.sleep(5)
    status, result = ms.Exit_Debug_Mode()
    print("Exit debug mode:", status, result)
    time.sleep(2)
