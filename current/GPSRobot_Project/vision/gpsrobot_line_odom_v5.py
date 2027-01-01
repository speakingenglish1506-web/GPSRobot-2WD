import math


class LineOdomV5:

    K1 = math.pi * 0.20 / 1102.0
    K2 = math.pi * 0.20 / 1040.0

    def __init__(self):
        self.reset(0, 0, 0.0)

    @staticmethod
    def wrap(angle):
        return math.atan2(
            math.sin(angle),
            math.cos(angle)
        )

    def reset(self, count1, count2, yaw):
        self.x = 0.0
        self.y = 0.0
        self.s = 0.0
        self.theta = 0.0
        self.yaw0 = float(yaw)
        self.n1 = int(count1)
        self.n2 = int(count2)

    def update(self, count1, count2, yaw):

        n1 = int(count1)
        n2 = int(count2)

        theta = self.wrap(
            float(yaw) - self.yaw0
        )

        ds1 = (self.n1 - n1) * self.K1
        ds2 = (self.n2 - n2) * self.K2

        ds = 0.5 * (ds1 + ds2)

        dtheta = self.wrap(
            theta - self.theta
        )

        theta_mid = self.theta + 0.5*dtheta

        self.x += ds * math.cos(theta_mid)
        self.y += ds * math.sin(theta_mid)
        self.s += ds

        self.n1 = n1
        self.n2 = n2
        self.theta = theta

        return self.x, self.y, self.theta
