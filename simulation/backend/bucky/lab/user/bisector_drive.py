from bucky.lab import DriveModule, O, Param, Vec2, register


@register
class BisectorDrive(DriveModule):
    """Drive to A on the bisector of ∠CBO, at radius (behind_dist + |BO|) / 2 around the ball."""

    name = "bisector"
    params = {
        "behind_dist": Param(20.0, 5.0, 60.0, 1.0, "Distance of C behind the ball (cm)"),
    }

    def target(self, ctx):
        B = ctx.ball
        if B is None:
            return None
        C = B - Vec2(0.0, self.p.behind_dist)
        ctx.mark("C", C)
        BO = O - B
        if BO.norm() < 1e-6:
            return C
        s = (C - B).unit() + BO.unit()
        if s.norm() < 1e-6:
            s = Vec2(1.0, 0.0)
        r = (self.p.behind_dist + BO.norm()) / 2
        return B + s.unit() * r
