"""Offline keyboard practice with ideal attitude response and simple translation."""
from dataclasses import dataclass
import math


@dataclass
class HoverPractice:
    x: float = 0.
    y: float = 0.
    z: float = 0.
    vx: float = 0.
    vy: float = 0.
    vz: float = 0.
    heading: float = 0.

    def step(self, command, dt):
        """Use game-scale lift and damping so release leaves visible momentum."""
        self.heading = (self.heading + math.radians(command.yaw)*dt) % math.tau
        lift = 9.81 * (command.thrust/30000)
        forward = lift*math.sin(math.radians(command.pitch))
        right = lift*math.sin(math.radians(command.roll))
        cos_yaw, sin_yaw = math.cos(self.heading), math.sin(self.heading)
        self.vz += (lift*math.cos(math.radians(command.pitch))*math.cos(math.radians(command.roll))
                    - 9.81 - .5*self.vz)*dt
        self.z += self.vz*dt
        if self.z <= 0:
            self.z = self.vz = self.vx = self.vy = 0.
            return
        self.vx += (right*cos_yaw - forward*sin_yaw - .5*self.vx)*dt
        self.vy += (right*sin_yaw + forward*cos_yaw - .5*self.vy)*dt
        self.x += self.vx*dt
        self.y += self.vy*dt

    def draw(self, pg, screen, font):
        """Use a fixed top view and height gauge to expose drift and momentum."""
        pg.draw.line(screen, '#415363', (22, 310), (708, 310))
        center = (235, 440)
        scale = 64
        drone = (round(center[0] + self.x*scale), round(center[1] - self.y*scale))
        with_clip = pg.Rect(22, 348, 424, 186)
        screen.set_clip(with_clip)
        pg.draw.circle(screen, '#415363', center, round(.5*scale), 2)
        pg.draw.circle(screen, '#91d9ff', drone, 8)
        nose = (round(drone[0] - 18*math.sin(self.heading)), round(drone[1] - 18*math.cos(self.heading)))
        pg.draw.line(screen, '#ffc48d', drone, nose, 3)
        screen.set_clip(None)
        pg.draw.rect(screen, '#415363', with_clip, 1)
        screen.blit(font.render('Top view · hold inside the ring', True, '#e4edf7'), (22, 322))
        screen.blit(font.render(f'Height {self.z:.2f} m', True, '#e4edf7'), (468, 322))
        pg.draw.line(screen, '#415363', (487, 350), (487, 524), 4)
        for height, label in ((0., 'Ground'), (.5, '0.5 m target'), (1.5, '1.5 m')):
            line_y = 524-round(height*116)
            pg.draw.line(screen, '#a5b8ca', (481, line_y), (495, line_y))
            screen.blit(font.render(label, True, '#a5b8ca'), (504, line_y-8))
        height_y = 524-round(min(self.z, 1.5)*116)
        pg.draw.circle(screen, '#91d9ff', (487, height_y), 6)
        screen.blit(font.render(f'Drift {math.hypot(self.x, self.y):.2f} m', True, '#e4edf7'), (22, 551))
        screen.blit(font.render(f'Vertical speed {self.vz:+.2f} m/s', True, '#e4edf7'), (468, 551))
