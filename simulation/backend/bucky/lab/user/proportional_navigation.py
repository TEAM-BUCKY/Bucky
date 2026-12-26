import math

from bucky.lab import DriveCommand, DriveModule, Param, Vec2, register


@register
class ProportionalNavigation(DriveModule):
    """Turn the velocity N times as fast as the line of sight to a ball with a fake downward speed."""

    name = "proportional_navigation"
    params = {
        "gain": Param(3.0, 0.5, 10.0, 0.5, "Navigation constant N"),
        "fake_speed": Param(0.5, 0.0, 2.0, 0.1, "Fake ball speed, fraction of the robot's speed"),
    }

    def reset(self):
        self.velocity = None

    def command(self, ctx):
        ball = ctx.ball
        if ball is None or ball.norm() < 1e-6:
            return DriveCommand(Vec2(0.0, 0.0), 0.0)
        if self.velocity is None:
            self.velocity = ball.unit()
        relative = Vec2(0.0, -self.p.fake_speed) - self.velocity
        max_cm_s = 523.6 * self.p.speed
        line_of_sight_rate = ball.cross(relative) * max_cm_s / ball.dot(ball)
        turn = self.p.gain * line_of_sight_rate * ctx.dt
        c, s = math.cos(turn), math.sin(turn)
        v = self.velocity
        self.velocity = Vec2(c * v.x - s * v.y, s * v.x + c * v.y).unit()
        return DriveCommand(self.velocity, self.p.speed)
