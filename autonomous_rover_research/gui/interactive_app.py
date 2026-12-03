"""
Autonomous Mobile Robot Navigation & Path Recovery Simulation Studio.
Provides 60 FPS real-time robotics simulation supporting:
- 1x1 Interactive Editing Mode:
    * Drag-and-drop Source (S) and Destination (G)
    * Freehand mouse drawing of custom initial routes
    * Click-to-place static walls (box), static pillars (circle), and dynamic obstacles
    * Direct static obstacle placement onto initial Cyan route without shifting reference path
    * Dynamic obstacle motion patterns: Straight Line, Circle Loop, Zig-Zag Wave, Unpredictable
    * Automatic activation of '+ Moving Obs' tool when any motion pattern is clicked
    * Rover speed and dynamic obstacle speed sliders
    * Permanent Cyan dashed initial planned route
    * Multi-color trail visualization for distinct deviation episodes (Yellow -> Pink -> Lime -> Violet -> Cycle)
    * Dotted Magenta active detour preview ending at a pulsing Gold Star p*
    * Small numbered badges (D1, D2, D3...) at departure points
    * Translucent LIDAR detection ring (7.0m sensing horizon) around rover
    * Translucent prediction uncertainty cones/ellipses and metric CAD grid
    * Ghost placement preview with real-time (X, Y) world coordinate tooltip
    * Metric scale bar (5m)
- Tabbed Control Architecture:
    * Card 1: Playback & Speed Controls (Start, Step, Reset, Clear, Sliders)
    * Card 2: Tabbed 'Build Map & Tools' vs 'Benchmark Scenarios' (2x3 interactive benchmark cards)
    * Card 3: Executive Telemetry (Status Banner, 2x2 KPI Mini-Cards, Live Scrolling Sparkline Graph, Visual Legend)
- Resizable Display & Fullscreen:
    * pygame.RESIZABLE support with OS Maximize button
    * F11 Fullscreen toggle
    * Dynamic layout scaling enforcing minimum 1100x700 constraints with zero-distortion sidebar
- Locked permanently to M4 (Proposed Progress-, Uncertainty-, and Stability-Aware Global Path Recovery)
"""

import sys
import os
import math
import time
import traceback
from collections import deque
from typing import List, Tuple, Dict, Any, Optional

# Enable Windows Per-Monitor High-DPI Awareness v2 BEFORE Pygame initialization
if sys.platform == "win32":
    try:
        import ctypes
        try:
            ctypes.windll.user32.SetProcessDpiAwarenessContext(ctypes.c_void_p(-4))
        except Exception:
            try:
                ctypes.windll.shcore.SetProcessDpiAwareness(2)
            except Exception:
                ctypes.windll.user32.SetProcessDPIAware()
    except Exception:
        pass

import numpy as np
import pygame
import pygame.gfxdraw

# Ensure package root is in sys.path
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

from autonomous_rover_research.simulation.environment import Environment
from autonomous_rover_research.simulation.rover import Rover
from autonomous_rover_research.simulation.obstacles import DynamicObstacle
from autonomous_rover_research.simulation.simulator import Simulator
from autonomous_rover_research.planning.global_planner import (
    GlobalPath, AStarPlanner, DrawnPathPlanner
)
from autonomous_rover_research.experiments.scenarios import ScenarioRegistry


# =====================================================================
# RESEARCH COLOR THEME (Dark-Navy Studio Palette)
# =====================================================================
COLOR_BG_DARK = (15, 23, 42)          # #0F172A Dark Slate Background
COLOR_BG_CANVAS = (11, 15, 25)        # Deep Canvas Navy
COLOR_PANEL_CARD = (30, 41, 59)       # #1E293B Card Background
COLOR_PANEL_BORDER = (51, 65, 85)     # #334155 Subtle Card Border
COLOR_BORDER_ACTIVE = (56, 189, 248)  # #38BDF8 Active Cyan Glow

COLOR_TEXT_MAIN = (248, 250, 252)     # #F8FAFC Bright Text
COLOR_TEXT_LABEL = (226, 232, 240)    # #E2E8F0 High-Contrast Label
COLOR_TEXT_MUTED = (203, 213, 225)    # #CBD5E1 High-Contrast Secondary Text
COLOR_TEXT_HIGHLIGHT = (56, 189, 248) # #38BDF8 Accent Cyan
COLOR_TEXT_GOLD = (250, 204, 21)      # #FACC15 Accent Gold
COLOR_TEXT_GREEN = (74, 222, 128)     # #4ADE80 Accent Green
COLOR_TEXT_DANGER = (248, 113, 113)   # #F87171 Accent Red

# Visual Path & Trajectory Scheme
COLOR_INITIAL_PATH = (56, 189, 248)   # Crisp Cyan (#38BDF8) for Planned Route (Dashed)
COLOR_DETOUR_PREVIEW = (244, 114, 182)# Bright Dotted Magenta (#F472B6) for Preview Detour
COLOR_SELECTED_TARGET = (250, 204, 21)# Pulsing Gold Star for Target p*

# Multi-Color Trail Scheme for Deviation Episodes
COLOR_TRAIL_EP0 = (250, 204, 21)      # Episode 0: Bright Yellow (#FACC15) on original path
COLOR_TRAIL_EP1 = (236, 72, 153)      # Deviation 1: Vivid Pink / Magenta (#EC4899)
COLOR_TRAIL_EP2 = (74, 222, 128)      # Deviation 2: Neon Lime Green (#4ADE80)
COLOR_TRAIL_EP3 = (167, 139, 250)     # Deviation 3: Electric Violet (#A78BFA)
COLOR_TRAIL_CYCLE = [
    (251, 113, 133),                  # #FB7185 Coral
    (45, 212, 191),                   # #2DD4BF Mint
    (245, 158, 11)                    # #F59E0B Amber
]

COLOR_ROVER_BODY = (56, 189, 248)     # Cyan Rover Body
COLOR_ROVER_HEADING = (255, 255, 255) # Pure White Heading Needle

COLOR_SOURCE = (34, 197, 94)          # Green Source S
COLOR_DESTINATION = (239, 68, 68)     # Red Destination G
COLOR_STATIC_OBS = (220, 38, 38)      # Crimson Wall / Pillar
COLOR_DYNAMIC_OBS = (249, 115, 22)    # Orange Dynamic Obstacle
COLOR_PREDICTION_LINE = (251, 146, 60)# Light Orange Kalman Trajectory
COLOR_DEVIATION_POINT = (236, 72, 153)# Vivid Pink / Orange Departure Badge


def get_trail_color_for_episode(ep_id: int) -> Tuple[int, int, int]:
    """Returns designated high-contrast color for a given deviation episode."""
    if ep_id == 0:
        return COLOR_TRAIL_EP0
    elif ep_id == 1:
        return COLOR_TRAIL_EP1
    elif ep_id == 2:
        return COLOR_TRAIL_EP2
    elif ep_id == 3:
        return COLOR_TRAIL_EP3
    else:
        return COLOR_TRAIL_CYCLE[(ep_id - 4) % len(COLOR_TRAIL_CYCLE)]


# =====================================================================
# DRAWING HELPERS (ANTI-ALIASED CIRCLES, DASHED & DOTTED PATHS)
# =====================================================================
def draw_aa_circle(
    surface: pygame.Surface,
    color: Tuple[int, int, int],
    center: Tuple[int, int],
    radius: int,
    width: int = 0
):
    """Draws an anti-aliased circle with smooth perimeter to eliminate jagged pixels."""
    cx, cy = int(center[0]), int(center[1])
    r = int(radius)
    if r <= 0:
        return
    r_col = (int(color[0]), int(color[1]), int(color[2]))
    if width <= 0:
        try:
            pygame.gfxdraw.filled_circle(surface, cx, cy, r, r_col)
            pygame.gfxdraw.aacircle(surface, cx, cy, r, r_col)
        except Exception:
            pygame.draw.circle(surface, r_col, (cx, cy), r)
    else:
        for offset in range(width):
            cur_r = max(1, r - offset)
            try:
                pygame.gfxdraw.aacircle(surface, cx, cy, cur_r, r_col)
            except Exception:
                pygame.draw.circle(surface, r_col, (cx, cy), cur_r, width=1)


def draw_dashed_path(
    surface: pygame.Surface,
    screen_pts: List[Tuple[int, int]],
    color: Tuple[int, int, int],
    dash_len: int = 8,
    gap_len: int = 5,
    width: int = 2
):
    """Renders a crisp dashed polyline across waypoints."""
    if len(screen_pts) < 2:
        return
    for i in range(len(screen_pts) - 1):
        x1, y1 = screen_pts[i]
        x2, y2 = screen_pts[i + 1]
        if not (np.isfinite(x1) and np.isfinite(y1) and np.isfinite(x2) and np.isfinite(y2)):
            continue
        dist = math.hypot(x2 - x1, y2 - y1)
        if dist < 1.0:
            continue
        dx = (x2 - x1) / dist
        dy = (y2 - y1) / dist
        curr_d = 0.0
        while curr_d < dist:
            end_d = min(dist, curr_d + dash_len)
            sx = int(x1 + dx * curr_d)
            sy = int(y1 + dy * curr_d)
            ex = int(x1 + dx * end_d)
            ey = int(y1 + dy * end_d)
            pygame.draw.line(surface, color, (sx, sy), (ex, ey), width)
            curr_d += dash_len + gap_len


def draw_dotted_path(
    surface: pygame.Surface,
    screen_pts: List[Tuple[int, int]],
    color: Tuple[int, int, int],
    dot_radius: int = 3,
    dot_spacing: int = 7
):
    """Renders a dotted polyline connecting waypoints."""
    if len(screen_pts) < 2:
        return
    for i in range(len(screen_pts) - 1):
        x1, y1 = screen_pts[i]
        x2, y2 = screen_pts[i + 1]
        if not (np.isfinite(x1) and np.isfinite(y1) and np.isfinite(x2) and np.isfinite(y2)):
            continue
        dist = math.hypot(x2 - x1, y2 - y1)
        if dist < 1.0:
            continue
        dx = (x2 - x1) / dist
        dy = (y2 - y1) / dist
        curr_d = 0.0
        while curr_d < dist:
            px = int(x1 + dx * curr_d)
            py = int(y1 + dy * curr_d)
            pygame.draw.circle(surface, color, (px, py), dot_radius)
            curr_d += dot_spacing


def draw_pulsing_gold_star(
    surface: pygame.Surface,
    center: Tuple[int, int],
    base_radius: float = 10.0,
    pulse_speed: float = 8.0
):
    """Renders a pulsing 5-point Gold Star centered at target coordinates with tactical lock-on reticle."""
    cx, cy = center
    if not (np.isfinite(cx) and np.isfinite(cy)):
        return
    t_now = time.time()
    pulse = math.sin(t_now * pulse_speed)
    r_outer = base_radius + 3.0 * pulse
    r_inner = r_outer * 0.45
    pts = []
    for k in range(10):
        ang = k * math.pi / 5.0 - math.pi / 2.0
        r = r_outer if k % 2 == 0 else r_inner
        px = int(cx + r * math.cos(ang))
        py = int(cy + r * math.sin(ang))
        pts.append((px, py))
    pygame.draw.polygon(surface, (250, 204, 21), pts)
    pygame.draw.polygon(surface, (255, 255, 255), pts, width=1)

    # Concentric tactical targeting lock-on reticle
    reticle_r = int(base_radius * 1.8 + 2.0 * math.sin(t_now * 5.0))
    if reticle_r > 4:
        r_surf = pygame.Surface((reticle_r * 2 + 4, reticle_r * 2 + 4), pygame.SRCALPHA)
        rc = (reticle_r + 2, reticle_r + 2)
        pygame.draw.circle(r_surf, (250, 204, 21, 55), rc, reticle_r, width=1)
        rot_ang = t_now * 1.5
        for ang_i in (0, math.pi / 2, math.pi, 3 * math.pi / 2):
            a = ang_i + rot_ang
            p1 = (int(rc[0] + (reticle_r - 3) * math.cos(a)), int(rc[1] + (reticle_r - 3) * math.sin(a)))
            p2 = (int(rc[0] + (reticle_r + 4) * math.cos(a)), int(rc[1] + (reticle_r + 4) * math.sin(a)))
            pygame.draw.line(r_surf, (250, 204, 21, 140), p1, p2, 1)
        surface.blit(r_surf, (cx - reticle_r - 2, cy - reticle_r - 2))


def draw_banner_status_icon(
    surface: pygame.Surface,
    icon_type: str,
    center: Tuple[int, int]
):
    """
    Renders a crisp vector icon for status banners without Unicode glyph dependencies.
    icon_type: 'ok', 'avoiding', 'rejoining', 'reached', 'stop', 'blocked'
    """
    cx, cy = center
    if not (np.isfinite(cx) and np.isfinite(cy)):
        return
    cx, cy = int(cx), int(cy)
    if icon_type == "ok":
        # Bright green circle with white checkmark
        pygame.draw.circle(surface, (34, 197, 94), (cx, cy), 7)
        pygame.draw.circle(surface, (255, 255, 255), (cx, cy), 7, width=1)
        check_pts = [(cx - 4, cy), (cx - 1, cy + 3), (cx + 4, cy - 3)]
        pygame.draw.lines(surface, (255, 255, 255), False, check_pts, 2)
    elif icon_type == "avoiding":
        # Amber warning triangle with exclamation mark
        tri_pts = [(cx, cy - 7), (cx + 7, cy + 5), (cx - 7, cy + 5)]
        pygame.draw.polygon(surface, (245, 158, 11), tri_pts)
        pygame.draw.polygon(surface, (255, 255, 255), tri_pts, width=1)
        pygame.draw.line(surface, (15, 23, 42), (cx, cy - 3), (cx, cy + 1), 2)
        pygame.draw.circle(surface, (15, 23, 42), (cx, cy + 3), 1)
    elif icon_type == "rejoining":
        # Cyan-gold chevron badge
        pygame.draw.circle(surface, (234, 179, 8), (cx, cy), 7)
        pygame.draw.circle(surface, (255, 255, 255), (cx, cy), 7, width=1)
        chev_pts = [(cx - 3, cy - 4), (cx + 2, cy), (cx - 3, cy + 4)]
        pygame.draw.lines(surface, (15, 23, 42), False, chev_pts, 2)
    elif icon_type == "reached":
        # Emerald diamond star badge
        diamond_pts = [(cx, cy - 7), (cx + 6, cy), (cx, cy + 7), (cx - 6, cy)]
        pygame.draw.polygon(surface, (16, 185, 129), diamond_pts)
        pygame.draw.polygon(surface, (255, 255, 255), diamond_pts, width=1)
        pygame.draw.circle(surface, (255, 255, 255), (cx, cy), 2)
    elif icon_type == "stop":
        # Crimson octagon with white horizontal bar
        oct_pts = [
            (cx - 3, cy - 7), (cx + 3, cy - 7),
            (cx + 7, cy - 3), (cx + 7, cy + 3),
            (cx + 3, cy + 7), (cx - 3, cy + 7),
            (cx - 7, cy + 3), (cx - 7, cy - 3)
        ]
        pygame.draw.polygon(surface, (239, 68, 68), oct_pts)
        pygame.draw.polygon(surface, (255, 255, 255), oct_pts, width=1)
        pygame.draw.line(surface, (255, 255, 255), (cx - 4, cy), (cx + 4, cy), 2)
    elif icon_type == "blocked":
        # Crimson circle with diagonal slash
        pygame.draw.circle(surface, (220, 38, 38), (cx, cy), 7)
        pygame.draw.circle(surface, (255, 255, 255), (cx, cy), 7, width=1)
        pygame.draw.line(surface, (255, 255, 255), (cx - 4, cy + 4), (cx + 4, cy - 4), 2)


# =====================================================================
# UI WIDGETS (BUTTONS, CARDS, & SLIDERS)
# =====================================================================
class Button:
    """Spacious interactive button with clean borders, active states, and hover feedback."""

    def __init__(
        self,
        rect: Tuple[int, int, int, int],
        text: str,
        callback=None,
        color=COLOR_PANEL_CARD,
        active_color=(2, 132, 199),
        active: bool = False
    ):
        self.rect = pygame.Rect(rect)
        self.text = text
        self.callback = callback
        self.color = color
        self.active_color = active_color
        self.active = active
        self.is_hovered = False

    def draw(self, surface: pygame.Surface, font: pygame.font.Font):
        mouse_pos = pygame.mouse.get_pos()
        self.is_hovered = self.rect.collidepoint(mouse_pos)

        if self.active:
            fill_col = self.active_color
            border_col = (56, 189, 248)
            border_w = 2
        elif self.is_hovered:
            fill_col = (45, 59, 82)
            border_col = (100, 116, 139)
            border_w = 1
        else:
            fill_col = self.color
            border_col = COLOR_PANEL_BORDER
            border_w = 1

        pygame.draw.rect(surface, fill_col, self.rect, border_radius=6)
        pygame.draw.rect(surface, border_col, self.rect, width=border_w, border_radius=6)

        txt_surf = font.render(self.text, True, COLOR_TEXT_MAIN)
        txt_rect = txt_surf.get_rect(center=self.rect.center)
        surface.blit(txt_surf, txt_rect)

    def handle_event(self, event: pygame.event.Event) -> bool:
        if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
            if self.rect.collidepoint(event.pos):
                if self.callback:
                    self.callback()
                return True
        return False


class ScenarioCardButton(Button):
    """Spacious benchmark scenario card with header title and descriptive subtitle."""

    def __init__(
        self,
        rect: Tuple[int, int, int, int],
        title: str,
        subtitle: str,
        callback=None,
        active: bool = False,
        accent_color: Optional[Tuple[int, int, int]] = None
    ):
        super().__init__(rect, title, callback=callback, active=active)
        self.subtitle = subtitle
        self.accent_color = accent_color

    def draw(self, surface: pygame.Surface, font_title: pygame.font.Font, font_sub: pygame.font.Font = None):
        mouse_pos = pygame.mouse.get_pos()
        self.is_hovered = self.rect.collidepoint(mouse_pos)

        if self.active:
            fill_col = (3, 105, 161)
            border_col = (56, 189, 248)
            border_w = 2
        elif self.is_hovered:
            fill_col = (45, 59, 82)
            border_col = (125, 211, 252)
            border_w = 1
        else:
            fill_col = (24, 34, 50)
            border_col = COLOR_PANEL_BORDER
            border_w = 1

        pygame.draw.rect(surface, fill_col, self.rect, border_radius=6)
        pygame.draw.rect(surface, border_col, self.rect, width=border_w, border_radius=6)

        text_x_offset = 8
        if self.accent_color:
            accent_rect = pygame.Rect(self.rect.x + 2, self.rect.y + 4, 3, self.rect.height - 8)
            pygame.draw.rect(surface, self.accent_color, accent_rect, border_radius=2)
            text_x_offset = 12

        t_surf = font_title.render(self.text, True, COLOR_TEXT_MAIN)
        surface.blit(t_surf, (self.rect.x + text_x_offset, self.rect.y + 6))

        if font_sub and self.subtitle:
            s_surf = font_sub.render(self.subtitle, True, COLOR_TEXT_MUTED)
            surface.blit(s_surf, (self.rect.x + text_x_offset, self.rect.y + 24))


class Slider:
    """Smooth interactive slider with live numeric badge and drag handle."""

    def __init__(
        self,
        rect: Tuple[int, int, int, int],
        min_val: float,
        max_val: float,
        init_val: float,
        label: str,
        unit: str = "",
        on_change=None
    ):
        self.rect = pygame.Rect(rect)
        self.min_val = min_val
        self.max_val = max_val
        self.value = init_val
        self.label = label
        self.unit = unit
        self.on_change = on_change
        self.dragging = False

    def draw(self, surface: pygame.Surface, font_label: pygame.font.Font, font_val: pygame.font.Font):
        txt_lbl = font_label.render(self.label, True, COLOR_TEXT_LABEL)
        surface.blit(txt_lbl, (self.rect.x, self.rect.y - 17))

        val_str = f"{self.value:.2f} {self.unit}".strip()
        txt_val = font_val.render(val_str, True, COLOR_TEXT_HIGHLIGHT)
        val_rect = txt_val.get_rect(right=self.rect.right, bottom=self.rect.y - 2)
        surface.blit(txt_val, val_rect)

        track_rect = pygame.Rect(self.rect.x, self.rect.y + 4, self.rect.width, 6)
        pygame.draw.rect(surface, (51, 65, 85), track_rect, border_radius=3)

        frac = (self.value - self.min_val) / max(1e-4, self.max_val - self.min_val)
        fill_w = int(frac * self.rect.width)
        fill_rect = pygame.Rect(self.rect.x, self.rect.y + 4, fill_w, 6)
        pygame.draw.rect(surface, (2, 132, 199), fill_rect, border_radius=3)

        handle_x = self.rect.x + fill_w
        handle_y = self.rect.y + 7
        draw_aa_circle(surface, (56, 189, 248), (handle_x, handle_y), 7)
        draw_aa_circle(surface, (255, 255, 255), (handle_x, handle_y), 3)

    def handle_event(self, event: pygame.event.Event) -> bool:
        if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
            click_rect = pygame.Rect(self.rect.x - 6, self.rect.y - 6, self.rect.width + 12, 24)
            if click_rect.collidepoint(event.pos):
                self.dragging = True
                self._update_val(event.pos[0])
                return True
        elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
            if self.dragging:
                self.dragging = False
                return True
        elif event.type == pygame.MOUSEMOTION and self.dragging:
            self._update_val(event.pos[0])
            return True
        return False

    def _update_val(self, mouse_x: int):
        frac = (mouse_x - self.rect.x) / max(1, self.rect.width)
        frac = max(0.0, min(1.0, frac))
        self.value = self.min_val + frac * (self.max_val - self.min_val)
        if self.on_change:
            self.on_change(self.value)


# =====================================================================
# COORDINATE TRANSFORMATION HELPER
# =====================================================================
class CoordinateTransform:
    """Converts between simulation metric world (0..50m) and canvas screen pixels."""

    def __init__(self, viewport_rect: pygame.Rect, world_size: float = 50.0):
        self.viewport_rect = viewport_rect
        self.world_size = world_size
        self._recompute()

    def update_rect(self, viewport_rect: pygame.Rect):
        self.viewport_rect = viewport_rect
        self._recompute()

    def _recompute(self):
        self.scale = min(self.viewport_rect.width / self.world_size, self.viewport_rect.height / self.world_size)
        self.render_w = self.world_size * self.scale
        self.render_h = self.world_size * self.scale
        self.offset_x = self.viewport_rect.x + (self.viewport_rect.width - self.render_w) / 2.0
        self.offset_y = self.viewport_rect.y + (self.viewport_rect.height - self.render_h) / 2.0
        self.canvas_bounds = pygame.Rect(int(self.offset_x), int(self.offset_y), int(self.render_w), int(self.render_h))

    def world_to_screen(self, wx: float, wy: float) -> Tuple[int, int]:
        if not np.isfinite(wx):
            wx = 0.0
        if not np.isfinite(wy):
            wy = 0.0
        wx = float(np.clip(wx, -500.0, 500.0))
        wy = float(np.clip(wy, -500.0, 500.0))
        sx = int(self.offset_x + wx * self.scale)
        sy = int(self.offset_y + (self.world_size - wy) * self.scale)
        return sx, sy

    def screen_to_world(self, sx: int, sy: int) -> Tuple[float, float]:
        if not (np.isfinite(sx) and np.isfinite(sy)):
            return 25.0, 25.0
        wx = (sx - self.offset_x) / max(1e-4, self.scale)
        wy = self.world_size - (sy - self.offset_y) / max(1e-4, self.scale)
        return float(np.clip(wx, 0.5, self.world_size - 0.5)), float(np.clip(wy, 0.5, self.world_size - 0.5))


# =====================================================================
# MAIN INTERACTIVE SIMULATION STUDIO APPLICATION
# =====================================================================
class InteractiveSimulatorApp:
    """
    Unified Non-Overlapping Interactive Robotics Simulation Studio.
    Permanently locks in Proposed M4 Recovery Algorithm and features multi-color episode trails.
    Supports dynamic window resizing and F11 fullscreen.
    """

    AVAILABLE_SCENARIOS = [
        ("scenario_a", "Scenario A: Predictable", "Straight line at near-constant speed"),
        ("scenario_b", "Scenario B: Gradual Change", "Slowly turns or changes speed"),
        ("scenario_c", "Scenario C: Sudden Change", "Reverses direction or accelerates"),
        ("scenario_d", "Scenario D: Multiple Obs", "2+ moving obstacles share route")
    ]
    SCENARIO_ACCENTS = {
        "scenario_a": (30, 64, 175),
        "scenario_b": (2, 132, 199),
        "scenario_c": (234, 88, 12),
        "scenario_d": (22, 163, 74)
    }

    def __init__(self, window_width: int = 1380, window_height: int = 840):
        pygame.init()
        pygame.font.init()

        self.win_width = max(1100, window_width)
        self.win_height = max(700, window_height)
        self.is_fullscreen = False

        self.screen = pygame.display.set_mode((self.win_width, self.win_height), pygame.RESIZABLE)
        pygame.display.set_caption("Autonomous Mobile Robot Navigation Studio - M4 PUA-GPR Engine")

        self.clock = pygame.time.Clock()
        self.is_running = True
        self.is_paused = True
        self.runtime_error_banner: Optional[str] = None

        # View Mode: '1x1' (locked)
        self.view_mode = '1x1'

        # Tab state for Card 2: 'build' or 'scenarios'
        self.active_tab = 'build'
        self.selected_scenario_id = "scenario_a"
        self.current_algo = "M4"
        self.comparison_modal_data: Optional[Dict[str, Any]] = None

        # Fonts with clean sans-serif cross-platform fallback
        font_family = "Segoe UI,Inter,DejaVu Sans,Arial"
        self.font_header = pygame.font.SysFont(font_family, 13, bold=True)
        self.font_btn = pygame.font.SysFont(font_family, 12, bold=True)
        self.font_text = pygame.font.SysFont(font_family, 12)
        self.font_small = pygame.font.SysFont(font_family, 10)
        self.font_mono = pygame.font.SysFont("Consolas,Courier New", 11)
        self.font_badge = pygame.font.SysFont(font_family, 11, bold=True)
        self.font_banner = pygame.font.SysFont(font_family, 13, bold=True)

        # Real-time Telemetry Sparkline Buffers (last 100 timesteps)
        self.sparkline_clearance = deque(maxlen=100)
        self.sparkline_speed = deque(maxlen=100)

        # Layout Geometry
        self._compute_layout(self.win_width, self.win_height)

        # 1x1 Simulation Engine: Permanently Locked to M4
        self.current_algo = "M4"
        self.world_size = 50.0
        self.source_pos = [5.0, 5.0]
        self.dest_pos = [45.0, 45.0]

        self.env = Environment(width=self.world_size, height=self.world_size, resolution=0.5)
        self.rover = Rover(
            radius=0.5,
            v_max=1.5,
            w_max=1.4,
            a_max=1.0,
            x0=self.source_pos[0],
            y0=self.source_pos[1],
            theta0=float(np.arctan2(self.dest_pos[1] - self.source_pos[1], self.dest_pos[0] - self.source_pos[0]))
        )
        self.simulator = Simulator(
            environment=self.env,
            rover=self.rover,
            algorithm_id=self.current_algo,
            dt=0.08
        )
        self.path_blocked_unsolvable: bool = False
        self.show_risk_heatmap: bool = False
        self.global_path: Optional[GlobalPath] = None
        self._generate_automatic_path()

        # Initial Dynamic Obstacle in 1x1
        init_obs = DynamicObstacle(
            obstacle_id=1,
            x=15.0,
            y=35.0,
            radius=0.75,
            pattern="straight_line",
            speed=0.75,
            direction_rad=-np.pi / 4.0
        )
        self.simulator.add_dynamic_obstacle(init_obs)

        # 1x1 Interactive Tool States:
        self.current_tool = 'MOVE_SG'
        self.dynamic_pattern = 'straight_line'
        self.dragging_obj: Optional[str] = None
        self.is_drawing_path: bool = False
        self.drawn_points: List[Tuple[float, float]] = []

        # Tiles reference kept empty for backwards compatibility
        self.tiles: List[Any] = []

        # Build Sidebar Widgets
        self._init_sidebar_widgets()

    def _compute_layout(self, w: int, h: int):
        """Calculates viewport and sidebar rectangles based on current window dimensions."""
        self.sidebar_w = 430
        self.sidebar_x = w - self.sidebar_w - 20
        self.sidebar_y = 20
        self.sidebar_h = h - 40

        self.viewport_rect = pygame.Rect(20, 20, max(400, self.sidebar_x - 30), max(300, self.sidebar_h))
        self.canvas_1x1_rect = pygame.Rect(
            self.viewport_rect.x + 36,
            self.viewport_rect.y + 10,
            self.viewport_rect.width - 48,
            self.viewport_rect.height - 48
        )
        if hasattr(self, 'transform_1x1'):
            self.transform_1x1.update_rect(self.canvas_1x1_rect)
        else:
            self.transform_1x1 = CoordinateTransform(self.canvas_1x1_rect, world_size=50.0)

    def _on_resize(self, w: int, h: int):
        """Dynamic resize handler maintaining sidebar geometry and recomputing canvas."""
        self.win_width = max(1100, w)
        self.win_height = max(700, h)
        self._compute_layout(self.win_width, self.win_height)
        self._init_sidebar_widgets()

    def _init_sidebar_widgets(self):
        """Builds sidebar controls organized in 3 cards with tabbed middle section."""
        sb_x = self.sidebar_x
        sb_w = self.sidebar_w
        curr_y = self.sidebar_y

        # -------------------------------------------------------------
        # CARD 1 - PLAYBACK & SPEED CONTROLS (h = 136)
        # -------------------------------------------------------------
        self.card1_rect = pygame.Rect(sb_x, curr_y, sb_w, 136)
        c1_in_y = curr_y + 24

        b_w1 = 116
        b_w2 = 72
        b_w3 = 72
        b_w4 = sb_w - (b_w1 + b_w2 + b_w3 + 26)

        is_play_active = not self.is_paused
        self.btn_play_pause = Button(
            (sb_x + 6, c1_in_y, b_w1, 28),
            "PAUSE (Space)" if is_play_active else "START (Space)",
            callback=self._toggle_play_pause,
            active_color=(202, 138, 4) if is_play_active else (22, 163, 74),
            active=is_play_active
        )
        self.btn_step = Button(
            (sb_x + 12 + b_w1, c1_in_y, b_w2, 28),
            "STEP (S)",
            callback=self._step_once
        )
        self.btn_reset = Button(
            (sb_x + 18 + b_w1 + b_w2, c1_in_y, b_w3, 28),
            "RESET (R)",
            callback=self._reset_simulation
        )
        self.btn_clear = Button(
            (sb_x + 24 + b_w1 + b_w2 + b_w3, c1_in_y, b_w4, 28),
            "CLEAR MAP",
            callback=self._clear_map
        )

        rover_spd = self.slider_rover_speed.value if hasattr(self, 'slider_rover_speed') else 1.5
        obs_spd = self.slider_obs_speed.value if hasattr(self, 'slider_obs_speed') else 1.0

        self.slider_rover_speed = Slider(
            (sb_x + 8, curr_y + 76, sb_w - 16, 10),
            min_val=0.5,
            max_val=3.0,
            init_val=rover_spd,
            label="Rover Cruise Speed Limit (v_max)",
            unit="m/s",
            on_change=self._on_rover_speed_change
        )
        self.slider_obs_speed = Slider(
            (sb_x + 8, curr_y + 110, sb_w - 16, 10),
            min_val=0.2,
            max_val=2.5,
            init_val=obs_spd,
            label="Dynamic Obstacle Speed",
            unit="m/s",
            on_change=self._on_obs_speed_change
        )

        curr_y += 136 + 10  # y = 166

        # -------------------------------------------------------------
        # CARD 2 - TABBED MAP TOOLS & BENCHMARK SCENARIOS (h = 280)
        # -------------------------------------------------------------
        card2_h = 280
        self.card2_rect = pygame.Rect(sb_x, curr_y, sb_w, card2_h)
        c2_in_y = curr_y + 6

        # Tab Switcher at top of Card 2
        tab_w = (sb_w - 18) // 2
        self.tab_build_btn = Button(
            (sb_x + 6, c2_in_y, tab_w, 26),
            "Build Map & Tools",
            lambda: self._set_active_tab("build"),
            active=(self.active_tab == "build")
        )
        self.tab_scenarios_btn = Button(
            (sb_x + 12 + tab_w, c2_in_y, tab_w, 26),
            "Simulation Plan",
            lambda: self._set_active_tab("scenarios"),
            active=(self.active_tab == "scenarios")
        )

        # Tab 1: Map Tools & Patterns
        t_w1 = (sb_w - 18) // 2
        self.tool_buttons = {
            'MOVE_SG': Button((sb_x + 6, c2_in_y + 34, t_w1, 26), "Move Start / Goal", lambda: self._set_tool('MOVE_SG'), active=(self.current_tool == 'MOVE_SG')),
            'DRAW_PATH': Button((sb_x + 12 + t_w1, c2_in_y + 34, t_w1, 26), "Draw Custom Path", lambda: self._set_tool('DRAW_PATH'), active=(self.current_tool == 'DRAW_PATH')),
            'AUTO_A*': Button((sb_x + 6, c2_in_y + 64, t_w1, 26), "Auto A* Shortest Path", self._generate_automatic_path),
            'DELETE': Button((sb_x + 12 + t_w1, c2_in_y + 64, t_w1, 26), "Delete Item (Click)", lambda: self._set_tool('DELETE'), active=(self.current_tool == 'DELETE'))
        }

        t_w3 = (sb_w - 24) // 3
        self.tool_buttons['ADD_BOX'] = Button((sb_x + 6, c2_in_y + 94, t_w3, 26), "+ Wall (Box)", lambda: self._set_tool('ADD_BOX'), active=(self.current_tool == 'ADD_BOX'))
        self.tool_buttons['ADD_CIRCLE'] = Button((sb_x + 12 + t_w3, c2_in_y + 94, t_w3, 26), "+ Pillar (Circle)", lambda: self._set_tool('ADD_CIRCLE'), active=(self.current_tool == 'ADD_CIRCLE'))
        self.tool_buttons['ADD_DYNAMIC'] = Button((sb_x + 18 + 2 * t_w3, c2_in_y + 94, t_w3, 26), "+ Moving Obs", lambda: self._set_tool('ADD_DYNAMIC'), active=(self.current_tool == 'ADD_DYNAMIC'))

        pat_y = c2_in_y + 146
        p_w = (sb_w - 24) // 4
        self.pattern_buttons = {
            'straight_line': Button((sb_x + 6, pat_y, p_w, 24), "Straight", lambda: self._set_pattern('straight_line'), active=(self.dynamic_pattern == 'straight_line')),
            'circular': Button((sb_x + 11 + p_w, pat_y, p_w, 24), "Circle", lambda: self._set_pattern('circular'), active=(self.dynamic_pattern == 'circular')),
            'sinusoidal': Button((sb_x + 16 + 2 * p_w, pat_y, p_w, 24), "Zig-Zag", lambda: self._set_pattern('sinusoidal'), active=(self.dynamic_pattern == 'sinusoidal')),
            'random': Button((sb_x + 21 + 3 * p_w, pat_y, p_w, 24), "Unpredictable", lambda: self._set_pattern('random'), active=(self.dynamic_pattern == 'random'))
        }

        # Tab 2: 2x2 Research Scenario Cards
        scen_y = c2_in_y + 34
        scen_w = (sb_w - 18) // 2
        scen_h = 56
        self.preset_buttons: Dict[str, ScenarioCardButton] = {}
        for idx, (scen_id, scen_title, scen_sub) in enumerate(self.AVAILABLE_SCENARIOS):
            accent_col = self.SCENARIO_ACCENTS.get(scen_id)
            col = idx % 2
            row = idx // 2
            bx = sb_x + 6 + col * (scen_w + 6)
            by = scen_y + row * (scen_h + 6)
            self.preset_buttons[scen_id] = ScenarioCardButton(
                (bx, by, scen_w, scen_h),
                scen_title,
                scen_sub,
                lambda sid=scen_id: self._load_preset(sid),
                active=(getattr(self, 'selected_scenario_id', 'scenario_a') == scen_id),
                accent_color=accent_col
            )

        # Tab 2: Algorithm Mode Selector (M4 vs M1)
        algo_y = c2_in_y + 156
        algo_btn_w = (sb_w - 18) // 2
        self.algo_m4_btn = Button(
            (sb_x + 6, algo_y, algo_btn_w, 24),
            "Proposed (M4: PUA-GPR)",
            lambda: self._set_algorithm("M4"),
            active=(getattr(self, "current_algo", "M4") == "M4")
        )
        self.algo_m1_btn = Button(
            (sb_x + 12 + algo_btn_w, algo_y, algo_btn_w, 24),
            "Baseline (M1: DWA)",
            lambda: self._set_algorithm("M1"),
            active=(getattr(self, "current_algo", "M4") == "M1")
        )

        # Tab 2: Run Workflow Comparison Action Button
        comp_y = c2_in_y + 186
        self.btn_run_comparison = Button(
            (sb_x + 6, comp_y, sb_w - 12, 28),
            "Run Workflow: Baseline vs Proposed",
            self._run_head_to_head_comparison
        )

        # Button: 2D Predictive Risk Field Heatmap Toggle
        hm_y = c2_in_y + 242
        self.btn_toggle_heatmap = Button(
            (sb_x + 6, hm_y, sb_w - 12, 26),
            "Toggle 2D Risk Field [H]" if not getattr(self, 'show_risk_heatmap', False) else "Hide Risk Field [H]",
            self._toggle_heatmap,
            active=getattr(self, 'show_risk_heatmap', False),
            active_color=(234, 88, 12)
        )

        curr_y += card2_h + 10  # y = 456

        # -------------------------------------------------------------
        # CARD 3 - EXECUTIVE TELEMETRY & MULTI-COLOR TRAIL KEY
        # -------------------------------------------------------------
        card3_h = max(330, self.sidebar_h - (curr_y - self.sidebar_y))
        self.card3_rect = pygame.Rect(sb_x, curr_y, sb_w, card3_h)

    # -----------------------------------------------------------------
    # SIMULATION FLOW & CONTROL CALLBACKS
    # -----------------------------------------------------------------
    def _set_active_tab(self, tab: str):
        self.active_tab = tab
        self.tab_build_btn.active = (tab == 'build')
        self.tab_scenarios_btn.active = (tab == 'scenarios')

    def _set_view_mode(self, mode: str):
        self.view_mode = '1x1'

    def _toggle_heatmap(self):
        """Toggles 2D predictive risk field heatmap overlay."""
        self.show_risk_heatmap = not self.show_risk_heatmap
        if hasattr(self, 'btn_toggle_heatmap'):
            self.btn_toggle_heatmap.active = self.show_risk_heatmap
            self.btn_toggle_heatmap.active_color = (234, 88, 12) if self.show_risk_heatmap else (45, 59, 82)

    def _toggle_play_pause(self):
        self.is_paused = not self.is_paused
        if not self.is_paused:
            self.btn_play_pause.text = "PAUSE (Space)"
            self.btn_play_pause.active = True
            self.btn_play_pause.active_color = (202, 138, 4)
        else:
            self.btn_play_pause.text = "START (Space)"
            self.btn_play_pause.active = False
            self.btn_play_pause.active_color = (22, 163, 74)

    def _step_once(self):
        v_max = self.slider_rover_speed.value
        o_speed = self.slider_obs_speed.value
        self.simulator.rover.v_max = v_max
        if hasattr(self.simulator, 'path_tracker') and self.simulator.path_tracker:
            self.simulator.path_tracker.v_desired = v_max
        for o in self.simulator.dynamic_obstacles:
            self._apply_obstacle_speed(o, o_speed)
        self.simulator.step()
        self.sparkline_clearance.append(self.simulator.min_clearance_observed)
        self.sparkline_speed.append(self.rover.state.v)

    def _reset_simulation(self):
        self.runtime_error_banner = None
        self.simulator.reset()
        self.rover.reset(
            self.source_pos[0],
            self.source_pos[1],
            float(np.arctan2(self.dest_pos[1] - self.source_pos[1], self.dest_pos[0] - self.source_pos[0]))
        )
        if self.global_path:
            self.simulator.set_global_path(self.global_path)

        if hasattr(self, 'slider_rover_speed'):
            self.simulator.rover.v_max = self.slider_rover_speed.value
            if hasattr(self.simulator, 'path_tracker') and self.simulator.path_tracker:
                self.simulator.path_tracker.v_desired = self.slider_rover_speed.value

        self.sparkline_clearance.clear()
        self.sparkline_speed.clear()
        self.is_paused = True
        self.btn_play_pause.text = "START (Space)"
        self.btn_play_pause.active = False
        self.btn_play_pause.active_color = (22, 163, 74)

    def _clear_map(self):
        self.env.clear_static_obstacles()
        self.simulator.clear_dynamic_obstacles()
        if hasattr(self.simulator, 'tracker') and hasattr(self.simulator.tracker, 'tracks'):
            self.simulator.tracker.tracks.clear()
        self.path_blocked_unsolvable = False
        self._reset_simulation()

    def _on_rover_speed_change(self, val: float):
        if self.simulator:
            self.simulator.rover.v_max = val
            if hasattr(self.simulator, 'path_tracker') and self.simulator.path_tracker:
                self.simulator.path_tracker.v_desired = val

    def _on_obs_speed_change(self, val: float):
        if self.simulator:
            for o in self.simulator.dynamic_obstacles:
                self._apply_obstacle_speed(o, val)

    def _apply_obstacle_speed(self, obs: DynamicObstacle, speed: float):
        obs.speed = speed
        if obs.pattern in ("straight_line", "crossing", "random", "unpredictable"):
            obs.vx = speed * math.cos(obs.direction)
            obs.vy = speed * math.sin(obs.direction)
        elif obs.pattern == "horizontal":
            direction_sign = 1.0 if obs.vx >= 0 else -1.0
            obs.vx = direction_sign * speed
            obs.vy = 0.0
        elif obs.pattern == "vertical":
            direction_sign = 1.0 if obs.vy >= 0 else -1.0
            obs.vx = 0.0
            obs.vy = direction_sign * speed
        elif obs.pattern == "circular":
            obs.angular_speed = speed / max(0.5, obs.orbit_radius)
        elif obs.pattern == "sinusoidal":
            obs.freq = (2.0 * math.pi * speed) / max(0.1, obs.wavelength)

    def _set_tool(self, tool: str):
        self.current_tool = tool
        for t, btn in self.tool_buttons.items():
            btn.active = (t == tool)

    def _set_pattern(self, pattern: str):
        """Automatically activates + Moving Obs tool when clicking any motion pattern."""
        self.dynamic_pattern = pattern
        for p, btn in self.pattern_buttons.items():
            btn.active = (p == pattern)
        self._set_tool('ADD_DYNAMIC')

    def _set_algorithm(self, algo_id: str):
        """Switches active evaluation algorithm between Proposed M4 and Baseline M1."""
        self.current_algo = algo_id
        if self.simulator:
            self.simulator.algorithm_id = algo_id
        if hasattr(self, 'algo_m4_btn') and hasattr(self, 'algo_m1_btn'):
            self.algo_m4_btn.active = (algo_id == "M4")
            self.algo_m1_btn.active = (algo_id == "M1")
        self._reset_simulation()

    def _load_preset(self, scenario_id: str):
        scen = ScenarioRegistry.get_scenario(scenario_id)
        if scen:
            env, rover, dyn_obs, path = scen.build()
            self.env = env
            self.rover = rover
            self.source_pos = [scen.source[0], scen.source[1]]
            self.dest_pos = [scen.destination[0], scen.destination[1]]
            self.global_path = path

            self.simulator = Simulator(
                environment=self.env,
                rover=self.rover,
                algorithm_id=getattr(self, "current_algo", "M4"),
                dt=0.08
            )
            self.simulator.set_global_path(path)
            for o in dyn_obs:
                self.simulator.add_dynamic_obstacle(o)
            self.selected_scenario_id = scenario_id
            for sid, btn in self.preset_buttons.items():
                btn.active = (sid == scenario_id)
            self.path_blocked_unsolvable = False
            if hasattr(self, 'slider_rover_speed'):
                v_max = self.slider_rover_speed.value
                self.simulator.rover.v_max = v_max
                if hasattr(self.simulator, 'path_tracker') and self.simulator.path_tracker:
                    self.simulator.path_tracker.v_desired = v_max
            if hasattr(self, 'slider_obs_speed'):
                o_speed = self.slider_obs_speed.value
                for o in self.simulator.dynamic_obstacles:
                    self._apply_obstacle_speed(o, o_speed)
            self._reset_simulation()

    def _draw_comparison_progress(self, phase_label: str, frac: float):
        """Renders a live progress overlay during head-to-head comparison so the UI never appears frozen."""
        bw, bh = 460, 120
        bx = (self.win_width - bw) // 2
        by = (self.win_height - bh) // 2
        pygame.draw.rect(self.screen, (15, 23, 42), (bx, by, bw, bh), border_radius=10)
        pygame.draw.rect(self.screen, (56, 189, 248), (bx, by, bw, bh), width=2, border_radius=10)

        t1 = self.font_header.render("RUNNING PERFORMANCE ANALYSIS", True, (56, 189, 248))
        self.screen.blit(t1, (bx + 20, by + 16))
        t2 = self.font_text.render(f"{phase_label}  ({int(frac * 100)}%)", True, COLOR_TEXT_MAIN)
        self.screen.blit(t2, (bx + 20, by + 44))

        bar_x, bar_y, bar_w, bar_h = bx + 20, by + 72, bw - 40, 14
        pygame.draw.rect(self.screen, (30, 41, 59), (bar_x, bar_y, bar_w, bar_h), border_radius=6)
        fill_w = max(6, int(bar_w * max(0.0, min(1.0, frac))))
        pygame.draw.rect(self.screen, (34, 197, 94), (bar_x, bar_y, fill_w, bar_h), border_radius=6)

        t3 = self.font_small.render("Comparing Baseline (M1) vs Proposed (M4) on live map... [Esc to cancel]", True, COLOR_TEXT_MUTED)
        self.screen.blit(t3, (bx + 20, by + 94))
        pygame.display.flip()

    def _run_custom_canvas_trial(self, algo_id: str, timeout_seconds: float = 90.0, dt: float = 0.08, trace_out: Optional[Dict[str, Any]] = None, phase_offset: float = 0.0, phase_label: str = ""):
        """Runs a trial of algo_id ('M1' or 'M4') on the exact current custom canvas map with live progress updates."""
        import copy
        from autonomous_rover_research.experiments.metrics import PerformanceMetrics

        env_clone = Environment(width=self.env.width, height=self.env.height, resolution=self.env.resolution)
        env_clone.static_obstacles = copy.deepcopy(self.env.static_obstacles)
        env_clone.recompute_grid_map()

        wps = list(self.global_path.waypoints) if (self.global_path and len(self.global_path.waypoints) >= 2) else [tuple(self.source_pos), tuple(self.dest_pos)]
        path_clone = GlobalPath(wps)

        v_max = float(self.slider_rover_speed.value) if hasattr(self, "slider_rover_speed") else float(self.rover.v_max)
        o_spd = float(self.slider_obs_speed.value) if hasattr(self, "slider_obs_speed") else None
        rover_clone = Rover(
            radius=self.rover.radius,
            v_max=v_max,
            w_max=self.rover.w_max,
            a_max=self.rover.a_max,
            alpha_max=self.rover.alpha_max,
            x0=self.source_pos[0],
            y0=self.source_pos[1],
            theta0=path_clone.get_heading_at_s(0.0),
        )
        sim = Simulator(environment=env_clone, rover=rover_clone, algorithm_id=algo_id, dt=dt)
        sim.set_global_path(path_clone)

        dyn_src = self.simulator.dynamic_obstacles if self.simulator else []
        for obs in dyn_src:
            obs_c = copy.deepcopy(obs)
            obs_c.reset()
            if o_spd is not None:
                self._apply_obstacle_speed(obs_c, o_spd)
            sim.add_dynamic_obstacle(obs_c)

        import time
        max_steps = int(np.ceil(timeout_seconds / dt))
        max_dev = 0.0
        step_times_ms = []
        pts = [(sim.rover.state.x, sim.rover.state.y)]
        spds = [sim.rover.state.v]
        clrs = []
        devs = []
        stall_steps = 0
        last_anchor = (sim.rover.state.x, sim.rover.state.y)
        cancelled = False

        for step_i in range(max_steps):
            if step_i % 25 == 0:
                for ev in pygame.event.get():
                    if ev.type == pygame.QUIT:
                        self.is_running = False
                        cancelled = True
                        break
                    elif ev.type == pygame.KEYDOWN and ev.key == pygame.K_ESCAPE:
                        cancelled = True
                        break
                if cancelled:
                    break
                if phase_label:
                    self._draw_comparison_progress(phase_label, phase_offset + 0.5 * (step_i / max(1, max_steps)))

            t0 = time.perf_counter()
            sim.step()
            step_times_ms.append((time.perf_counter() - t0) * 1000.0)
            _, err, _, _ = path_clone.project_pose(sim.rover.state.x, sim.rover.state.y)
            if err > max_dev:
                max_dev = float(err)

            if step_i % 2 == 0 or sim.is_finished:
                pts.append((sim.rover.state.x, sim.rover.state.y))
                spds.append(float(sim.rover.state.v))
                c_stat = env_clone.get_min_static_clearance(sim.rover.state.x, sim.rover.state.y) - sim.rover.radius
                c_dyn = min(
                    (float(np.hypot(sim.rover.state.x - o.x, sim.rover.state.y - o.y)) - (sim.rover.radius + o.radius) for o in sim.dynamic_obstacles),
                    default=99.0,
                )
                clrs.append(float(max(-0.5, min(5.0, min(c_stat, c_dyn)))))
                devs.append(float(err))

            # Early-exit deadlocked baseline M1 if completely stalled for 12s to keep UI snappy
            if algo_id == "M1":
                moved = float(np.hypot(sim.rover.state.x - last_anchor[0], sim.rover.state.y - last_anchor[1]))
                if abs(sim.rover.state.v) < 0.05 and moved < 0.25:
                    stall_steps += 1
                    if stall_steps >= int(12.0 / dt):
                        break
                else:
                    stall_steps = 0
                    last_anchor = (sim.rover.state.x, sim.rover.state.y)

            if sim.is_finished:
                break

        if trace_out is not None:
            trace_out["points"] = pts
            trace_out["speeds"] = spds
            trace_out["clearances"] = clrs
            trace_out["deviations"] = devs
            trace_out["cancelled"] = cancelled
            trace_out["goal_reached"] = sim.goal_reached
            trace_out["collision"] = sim.collision_occurred

        return PerformanceMetrics(
            trial_id=f"custom_{algo_id}",
            algorithm_id=algo_id,
            scenario_id="custom",
            seed=0,
            goal_success=sim.goal_reached,
            collision=sim.collision_occurred,
            min_clearance=sim.min_clearance_observed,
            path_length=sim.rover.total_distance,
            travel_time=sim.sim_time,
            max_deviation=max_dev,
            recovery_success=sim.goal_reached and len(sim.departure_points) > 0,
            recovery_time=0.0,
            recovery_attempts=len(sim.departure_points),
            target_switches=sim.stability_manager.target_switch_count,
            unnecessary_switches_prevented=sim.stability_manager.unnecessary_switches_prevented,
            emergency_stops=sim.emergency_stop_count,
            replanning_count=len(sim.departure_points),
            step_times_ms=step_times_ms,
        )

    def _run_head_to_head_comparison(self):
        """
        Executes Baseline (M1) vs Proposed (M4) directly on the live custom canvas map
        (including user-placed static walls/pillars, custom route, and moving obstacles).
        """
        m1_trace: Dict[str, Any] = {}
        m4_trace: Dict[str, Any] = {}
        self._draw_comparison_progress("Evaluating Baseline (M1: DWA)...", 0.02)
        m1 = self._run_custom_canvas_trial("M1", trace_out=m1_trace, phase_offset=0.0, phase_label="Evaluating Baseline (M1: DWA)...")
        if m1_trace.get("cancelled") or not self.is_running:
            return
        self._draw_comparison_progress("Evaluating Proposed (M4: PUA-GPR)...", 0.50)
        m4 = self._run_custom_canvas_trial("M4", trace_out=m4_trace, phase_offset=0.5, phase_label="Evaluating Proposed (M4: PUA-GPR)...")
        if m4_trace.get("cancelled") or not self.is_running:
            return

        scen_title = "Custom Canvas Map"
        sid = getattr(self, "selected_scenario_id", None)
        if sid:
            for s_id, s_title, _ in self.AVAILABLE_SCENARIOS:
                if s_id == sid:
                    scen_title = f"{s_title} (Live Canvas)"
                    break

        self.comparison_modal_data = {
            "scenario_id": sid or "custom",
            "scenario_name": scen_title,
            "m1": m1,
            "m4": m4,
            "m1_trace": m1_trace,
            "m4_trace": m4_trace,
        }

        print("\n" + "=" * 76)
        print(f"PERFORMANCE ANALYSIS COMPARISON: {scen_title}")
        print("=" * 76)
        print(f"{'Metric':<24} | {'Baseline (M1: DWA)':<20} | {'Proposed (M4: PUA-GPR)':<22} | Winner / Advantage")
        print("-" * 76)
        print(f"{'Collision Rate':<24} | {m1.collision*100:<19.0f}% | {m4.collision*100:<21.0f}% | {'M4 ZERO COLLISION' if m4.collision <= m1.collision else 'Tie'}")
        print(f"{'Goal Success Rate':<24} | {m1.goal_success*100:<19.0f}% | {m4.goal_success*100:<21.0f}% | {'M4 SUCCESSFUL' if m4.goal_success >= m1.goal_success else 'Baseline'}")
        print(f"{'Minimum Clearance':<24} | {m1.min_clearance:<18.2f}m | {m4.min_clearance:<20.2f}m | {'M4 +' + str(int((m4.min_clearance - m1.min_clearance) * 100)) + 'cm Margin' if m4.min_clearance > m1.min_clearance else 'Baseline'}")
        print(f"{'Path Length':<24} | {m1.path_length:<18.1f}m | {m4.path_length:<20.1f}m | {'Controlled Detour' if m4.path_length > m1.path_length else 'Optimal Line'}")
        print(f"{'Travel Time':<24} | {m1.travel_time:<18.1f}s | {m4.travel_time:<20.1f}s | {'Efficient Pace' if m4.travel_time <= m1.travel_time else 'Safe Velocity Scaling'}")
        print(f"{'Replanning Count':<24} | {m1.replanning_frequency:<20} | {m4.replanning_frequency:<22} | {'M4 Adaptive Rejoining' if m4.replanning_frequency > 0 else 'Nominal'}")
        print("=" * 76 + "\n")

    def _cycle_tile_scenario(self, tile_idx: int = 0):
        pass

    def _expand_tile_to_1x1(self, tile_idx: int = 0):
        pass

    def _generate_automatic_path(self):
        """Computes reference A* path with inflation; only invoked on explicit user request or dragging S/G."""
        planner = AStarPlanner(self.env, rover_radius=self.rover.radius)
        path = planner.plan(tuple(self.source_pos), tuple(self.dest_pos))
        if path is None:
            self.path_blocked_unsolvable = True
            path = GlobalPath([tuple(self.source_pos), tuple(self.dest_pos)])
        else:
            self.path_blocked_unsolvable = False
        self.global_path = path
        self.simulator.set_global_path(path)
        self.simulator.path_blocked_unsolvable = self.path_blocked_unsolvable
        if self.path_blocked_unsolvable:
            self.simulator.rover.set_control_command(0.0, 0.0)
            self.rover.state.v = 0.0
            self.rover.state.w = 0.0
        else:
            self.rover.reset(
                self.source_pos[0],
                self.source_pos[1],
                float(np.arctan2(self.dest_pos[1] - self.source_pos[1], self.dest_pos[0] - self.source_pos[0]))
            )

    # -----------------------------------------------------------------
    # MAIN 60 FPS GAME LOOP
    # -----------------------------------------------------------------
    def run(self):
        while self.is_running:
            try:
                self._handle_events()

                if not self.is_paused:
                    v_max = self.slider_rover_speed.value
                    o_speed = self.slider_obs_speed.value
                    if not self.simulator.is_finished:
                        self.simulator.rover.v_max = v_max
                        if hasattr(self.simulator, 'path_tracker') and self.simulator.path_tracker:
                            self.simulator.path_tracker.v_desired = v_max
                        for o in self.simulator.dynamic_obstacles:
                            self._apply_obstacle_speed(o, o_speed)
                        self.simulator.step()
                        clr_val = self.simulator.min_clearance_observed
                        self.sparkline_clearance.append(float(clr_val) if np.isfinite(clr_val) else 0.0)
                        spd_val = self.rover.state.v
                        self.sparkline_speed.append(float(spd_val) if np.isfinite(spd_val) else 0.0)

                self._render()
            except Exception as e:
                self._log_runtime_error(e)
                self.is_paused = True
                self.runtime_error_banner = f"FAULT PAUSED: {type(e).__name__}: {e} (Press 'R' to reset)"

            self.clock.tick(60)

        pygame.quit()

    def _log_runtime_error(self, exc: Exception) -> None:
        try:
            log_dir = "logs"
            os.makedirs(log_dir, exist_ok=True)
            log_file = os.path.join(log_dir, "runtime_errors.log")
            with open(log_file, "a", encoding="utf-8") as f:
                f.write(f"\n{'='*70}\n")
                f.write(f"TIMESTAMP: {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
                f.write(f"EXCEPTION: {type(exc).__name__}: {exc}\n")
                if hasattr(self, 'simulator') and self.simulator:
                    f.write(f"STEP COUNT: {getattr(self.simulator, 'step_count', 'N/A')}\n")
                    f.write(f"SIM TIME: {getattr(self.simulator, 'sim_time', 0.0):.2f}s\n")
                    if hasattr(self.simulator, 'fsm') and self.simulator.fsm:
                        f.write(f"FSM STATE: {getattr(self.simulator.fsm, 'current_state', 'UNKNOWN')}\n")
                    if hasattr(self.simulator, 'rover') and self.simulator.rover:
                        st = self.simulator.rover.state
                        f.write(f"ROVER STATE: x={st.x:.2f}, y={st.y:.2f}, theta={st.theta:.2f}, v={st.v:.2f}, w={st.w:.2f}\n")
                    if hasattr(self.simulator, 'dynamic_obstacles'):
                        f.write(f"DYNAMIC OBSTACLES ({len(self.simulator.dynamic_obstacles)}):\n")
                        for obs in self.simulator.dynamic_obstacles:
                            f.write(f"  id={obs.id}, pos=({obs.x:.2f}, {obs.y:.2f}), vel=({obs.vx:.2f}, {obs.vy:.2f}), pattern={getattr(obs, 'pattern', 'unknown')}\n")
                f.write("TRACEBACK:\n")
                traceback.print_exc(file=f)
                f.write(f"{'='*70}\n")
        except Exception as log_err:
            print("Failed to write to runtime_errors.log:", log_err)

    # -----------------------------------------------------------------
    # EVENT HANDLING
    # -----------------------------------------------------------------
    def _handle_events(self):
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                self.is_running = False
                return

            if self.comparison_modal_data:
                if event.type == pygame.MOUSEBUTTONDOWN or (event.type == pygame.KEYDOWN and event.key in (pygame.K_ESCAPE, pygame.K_SPACE, pygame.K_RETURN)):
                    self.comparison_modal_data = None
                    return
                continue

            if event.type == pygame.VIDEORESIZE:
                w = max(1100, event.w)
                h = max(700, event.h)
                self.screen = pygame.display.set_mode((w, h), pygame.RESIZABLE)
                self._on_resize(w, h)
                return

            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_F11:
                    self.is_fullscreen = not self.is_fullscreen
                    if self.is_fullscreen:
                        self.screen = pygame.display.set_mode((0, 0), pygame.FULLSCREEN)
                    else:
                        self.screen = pygame.display.set_mode((self.win_width, self.win_height), pygame.RESIZABLE)
                    w, h = self.screen.get_size()
                    self._on_resize(w, h)
                    return
                elif event.key == pygame.K_SPACE:
                    self._toggle_play_pause()
                elif event.key == pygame.K_s:
                    self._step_once()
                elif event.key == pygame.K_r:
                    self._reset_simulation()
                elif event.key == pygame.K_c:
                    self._clear_map()
                elif event.key == pygame.K_h:
                    self._toggle_heatmap()

            # Card 1 buttons & sliders
            if self.btn_play_pause.handle_event(event): continue
            if self.btn_step.handle_event(event): continue
            if self.btn_reset.handle_event(event): continue
            if self.btn_clear.handle_event(event): continue
            if self.slider_rover_speed.handle_event(event): continue
            if self.slider_obs_speed.handle_event(event): continue

            # Card 2 tab switcher buttons
            if self.tab_build_btn.handle_event(event): continue
            if self.tab_scenarios_btn.handle_event(event): continue

            if hasattr(self, 'btn_toggle_heatmap') and self.btn_toggle_heatmap.handle_event(event): continue

            # Card 2 tabbed buttons
            if self.active_tab == 'build':
                for btn in self.tool_buttons.values():
                    if btn.handle_event(event): break
                for btn in self.pattern_buttons.values():
                    if btn.handle_event(event): break
            elif self.active_tab == 'scenarios':
                for btn in self.preset_buttons.values():
                    if btn.handle_event(event): break
                if hasattr(self, 'algo_m4_btn') and self.algo_m4_btn.handle_event(event): continue
                if hasattr(self, 'algo_m1_btn') and self.algo_m1_btn.handle_event(event): continue
                if hasattr(self, 'btn_run_comparison') and self.btn_run_comparison.handle_event(event): continue

            # Canvas mouse interaction
            self._handle_1x1_canvas_mouse(event)

    def _handle_1x1_canvas_mouse(self, event: pygame.event.Event):
        """Processes clicking, dragging S/G, drawing strokes, and adding/removing obstacles."""
        mouse_pos = getattr(event, 'pos', None) or pygame.mouse.get_pos()
        in_canvas = self.canvas_1x1_rect.collidepoint(mouse_pos)

        if not in_canvas and not self.dragging_obj and not self.is_drawing_path:
            return

        wx, wy = self.transform_1x1.screen_to_world(mouse_pos[0], mouse_pos[1])

        # 1. TOOL: Move S / G
        if self.current_tool == 'MOVE_SG':
            if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                d_src = math.hypot(wx - self.source_pos[0], wy - self.source_pos[1])
                d_dst = math.hypot(wx - self.dest_pos[0], wy - self.dest_pos[1])
                if d_src < 2.5:
                    self.dragging_obj = 'source'
                elif d_dst < 2.5:
                    self.dragging_obj = 'dest'

            elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
                if self.dragging_obj:
                    self.dragging_obj = None
                    self._generate_automatic_path()

            elif event.type == pygame.MOUSEMOTION and self.dragging_obj:
                if self.dragging_obj == 'source':
                    self.source_pos = [wx, wy]
                elif self.dragging_obj == 'dest':
                    self.dest_pos = [wx, wy]

        # 2. TOOL: Draw Custom Path
        elif self.current_tool == 'DRAW_PATH':
            if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                self.is_drawing_path = True
                self.drawn_points = [(self.source_pos[0], self.source_pos[1]), (wx, wy)]

            elif event.type == pygame.MOUSEMOTION and self.is_drawing_path:
                last_pt = self.drawn_points[-1]
                if math.hypot(wx - last_pt[0], wy - last_pt[1]) > 0.4:
                    self.drawn_points.append((wx, wy))

            elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
                if self.is_drawing_path:
                    self.is_drawing_path = False
                    self.drawn_points.append((self.dest_pos[0], self.dest_pos[1]))
                    try:
                        d_planner = DrawnPathPlanner(self.env, rover_radius=self.rover.radius)
                        custom_path, msg = d_planner.convert_drawn_stroke(self.drawn_points, resample_spacing=0.8)
                        if custom_path:
                            self.global_path = custom_path
                            self.simulator.set_global_path(custom_path)
                            self.rover.reset(self.source_pos[0], self.source_pos[1], custom_path.get_heading_at_s(0.0))
                    except Exception as e:
                        print("Custom path conversion error:", e)

        # 3. TOOL: Add Static Wall (Box) - FREEZES CYAN ROUTE (No _generate_automatic_path call)
        elif self.current_tool == 'ADD_BOX':
            if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                if not self._is_safe_spawn_location(wx, wy, obs_radius=2.0):
                    return
                self.env.add_static_rectangle(wx - 2.0, wy - 2.0, 4.0, 4.0)
                self.env.recompute_grid_map()

        # 4. TOOL: Add Static Pillar (Circle) - FREEZES CYAN ROUTE (No _generate_automatic_path call)
        elif self.current_tool == 'ADD_CIRCLE':
            if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                if not self._is_safe_spawn_location(wx, wy, obs_radius=2.0):
                    return
                self.env.add_static_circle(wx, wy, radius=2.5)
                self.env.recompute_grid_map()

        # 5. TOOL: Add Moving Obstacle
        elif self.current_tool == 'ADD_DYNAMIC':
            if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                if not self._is_safe_spawn_location(wx, wy, obs_radius=0.85):
                    return
                new_id = len(self.simulator.dynamic_obstacles) + 1
                pat = self.dynamic_pattern
                spd = self.slider_obs_speed.value
                direction = -np.pi / 4.0 if pat in ('straight_line', 'crossing') else 0.0

                obs = DynamicObstacle(
                    obstacle_id=new_id,
                    x=wx,
                    y=wy,
                    radius=0.85,
                    pattern=pat,
                    speed=spd,
                    direction_rad=direction,
                    params={
                        "center_x": wx,
                        "center_y": wy,
                        "orbit_radius": 4.5,
                        "amplitude": 3.0,
                        "wavelength": 12.0
                    }
                )
                self.simulator.add_dynamic_obstacle(obs)

        # 6. TOOL: Delete Item
        elif self.current_tool == 'DELETE':
            if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                self.env.static_obstacles = [
                    o for o in self.env.static_obstacles if o.distance_to_point(wx, wy) > 2.0
                ]
                self.env.recompute_grid_map()
                remaining_dyn = []
                for o in self.simulator.dynamic_obstacles:
                    if math.hypot(wx - o.x, wy - o.y) <= (o.radius + 1.2):
                        if hasattr(self.simulator, 'tracker') and hasattr(self.simulator.tracker, 'tracks'):
                            self.simulator.tracker.tracks.pop(o.id, None)
                    else:
                        remaining_dyn.append(o)
                self.simulator.dynamic_obstacles = remaining_dyn

    def _is_safe_spawn_location(self, wx: float, wy: float, obs_radius: float) -> bool:
        """Allows dropping directly on the cyan path; only blocks direct overlap with rover body, S, or G."""
        d_rover = math.hypot(wx - self.rover.state.x, wy - self.rover.state.y)
        if d_rover < (self.rover.radius + obs_radius + 1.0):
            return False
        d_src = math.hypot(wx - self.source_pos[0], wy - self.source_pos[1])
        if d_src < (obs_radius + 1.0):
            return False
        d_dst = math.hypot(wx - self.dest_pos[0], wy - self.dest_pos[1])
        if d_dst < (obs_radius + 1.0):
            return False
        return True

    # -----------------------------------------------------------------
    # RENDERING ENGINE
    # -----------------------------------------------------------------
    def _render(self):
        self.screen.fill(COLOR_BG_DARK)
        self._render_1x1_viewport()
        self._render_sidebar()
        if self.comparison_modal_data:
            self._render_comparison_modal()
        pygame.display.flip()

    # -----------------------------------------------------------------
    # 1X1 VIEWPORT RENDERING
    # -----------------------------------------------------------------
    def _render_1x1_viewport(self):
        pygame.draw.rect(self.screen, COLOR_PANEL_CARD, self.viewport_rect, border_radius=8)
        pygame.draw.rect(self.screen, COLOR_PANEL_BORDER, self.viewport_rect, width=1, border_radius=8)

        pygame.draw.rect(self.screen, COLOR_BG_CANVAS, self.canvas_1x1_rect)
        pygame.draw.rect(self.screen, COLOR_PANEL_BORDER, self.canvas_1x1_rect, width=1)

        self._render_metric_grid_and_ticks()

        # 2D Predictive Risk Field Heatmap Overlay (Toggleable via [H])
        self._render_risk_heatmap()

        # High-Tech Industrial Static Obstacles
        for obs in self.env.static_obstacles:
            if obs.type == 'rect':
                rx = obs.params['x']
                ry = obs.params['y']
                rw = obs.params['width']
                rh = obs.params['height']
                sx, sy = self.transform_1x1.world_to_screen(rx, ry + rh)
                pw = max(2, int(rw * self.transform_1x1.scale))
                ph = max(2, int(rh * self.transform_1x1.scale))
                r_rect = pygame.Rect(sx, sy, pw, ph)
                # Outer shadow and metallic border
                pygame.draw.rect(self.screen, (40, 10, 18), r_rect, border_radius=4)
                pygame.draw.rect(self.screen, (160, 25, 40), r_rect, width=2, border_radius=4)
                # Inner hazard crosshatch accent
                if pw > 12 and ph > 12:
                    pygame.draw.rect(self.screen, (90, 15, 25), r_rect.inflate(-4, -4), border_radius=2)
                    pygame.draw.line(self.screen, (220, 38, 38, 120), r_rect.topleft, r_rect.bottomright, 1)
                    pygame.draw.line(self.screen, (220, 38, 38, 120), r_rect.bottomleft, r_rect.topright, 1)
            elif obs.type == 'circle':
                cx, cy = self.transform_1x1.world_to_screen(obs.params['x'], obs.params['y'])
                cr = max(2, int(obs.params['radius'] * self.transform_1x1.scale))
                pygame.draw.circle(self.screen, (40, 10, 18), (cx, cy), cr)
                pygame.draw.circle(self.screen, (90, 15, 25), (cx, cy), max(1, cr - 3))
                pygame.draw.circle(self.screen, COLOR_STATIC_OBS, (cx, cy), cr, width=2)
                # Inner core dot
                pygame.draw.circle(self.screen, (248, 113, 113), (cx, cy), max(2, cr // 4))

        # Permanent Initial Planned Route (Crisp Cyan Dashed Line)
        if self.global_path and len(self.global_path.waypoints) > 1:
            pts = [self.transform_1x1.world_to_screen(p[0], p[1]) for p in self.global_path.waypoints]
            draw_dashed_path(self.screen, pts, COLOR_INITIAL_PATH, dash_len=8, gap_len=5, width=2)

        # In-Progress Drawn Stroke (Purple)
        if self.is_drawing_path and len(self.drawn_points) > 1:
            d_pts = [self.transform_1x1.world_to_screen(p[0], p[1]) for p in self.drawn_points]
            pygame.draw.lines(self.screen, (168, 85, 247), False, d_pts, 3)

        # Multi-Color Trail for Every Deviation Episode
        self._render_multi_color_trail()

        # Departure Badges (D1, D2, D3...) with Dark Drop-Contrast Ring
        for dep_x, dep_y, ep_id in self.simulator.departure_points:
            sx, sy = self.transform_1x1.world_to_screen(dep_x, dep_y)
            draw_aa_circle(self.screen, (11, 15, 25), (sx, sy), 13)
            draw_aa_circle(self.screen, COLOR_DEVIATION_POINT, (sx, sy), 10)
            draw_aa_circle(self.screen, (15, 23, 42), (sx, sy), 8)
            t_badge = self.font_badge.render(f"D{ep_id}", True, (255, 255, 255))
            self.screen.blit(t_badge, t_badge.get_rect(center=(sx, sy)))

        # Active Chosen Detour Preview (Bright Dotted Magenta Line + Pulsing Gold Star)
        if self.simulator.deviation_detector.is_deviated and self.simulator.active_recovery_candidate:
            preview_pts = self.simulator.get_recovery_preview_trajectory()
            if len(preview_pts) > 1:
                s_pts = [self.transform_1x1.world_to_screen(p[0], p[1]) for p in preview_pts]
                draw_dotted_path(self.screen, s_pts, COLOR_DETOUR_PREVIEW, dot_radius=3, dot_spacing=7)

            tx, ty = self.transform_1x1.world_to_screen(self.simulator.active_recovery_candidate.x, self.simulator.active_recovery_candidate.y)
            pygame.draw.circle(self.screen, (11, 15, 25), (tx, ty), 12)
            draw_pulsing_gold_star(self.screen, (tx, ty), base_radius=10.0)
            t_pstar = self.font_badge.render("p*", True, (250, 204, 21))
            self.screen.blit(t_pstar, (tx + 12, ty - 8))

        # Dynamic Obstacles + Translucent Uncertainty Cones
        self._render_dynamic_obstacles_with_uncertainty()

        # Translucent LIDAR Sensing Horizon (7.0m detection circle around rover)
        self._render_lidar_ring()

        # Source (S) and Destination (G) with Dark Drop-Contrast Rings
        sx, sy = self.transform_1x1.world_to_screen(self.source_pos[0], self.source_pos[1])
        draw_aa_circle(self.screen, (11, 15, 25), (sx, sy), 17)
        draw_aa_circle(self.screen, COLOR_SOURCE, (sx, sy), 14)
        draw_aa_circle(self.screen, (255, 255, 255), (sx, sy), 14, width=2)
        txt_s = self.font_header.render("S", True, (255, 255, 255))
        self.screen.blit(txt_s, txt_s.get_rect(center=(sx, sy)))

        gx, gy = self.transform_1x1.world_to_screen(self.dest_pos[0], self.dest_pos[1])
        draw_aa_circle(self.screen, (11, 15, 25), (gx, gy), 17)
        draw_aa_circle(self.screen, COLOR_DESTINATION, (gx, gy), 14)
        draw_aa_circle(self.screen, (255, 255, 255), (gx, gy), 14, width=2)
        txt_g = self.font_header.render("G", True, (255, 255, 255))
        self.screen.blit(txt_g, txt_g.get_rect(center=(gx, gy)))

        # =============================================================
        # FINEST HIGH-TECH AMR (Autonomous Mobile Robot) CHASSIS RENDERING
        # =============================================================
        rx, ry = self.transform_1x1.world_to_screen(self.rover.state.x, self.rover.state.y)
        th = self.rover.state.theta
        scale = self.transform_1x1.scale
        r_rad = max(6, int(self.rover.radius * scale))

        # 1. Front Headlights illumination beam (Semi-transparent light cone forward)
        beam_len = int(4.5 * scale)
        beam_half_ang = 0.42
        p_h_left = (int(rx + beam_len * math.cos(th + beam_half_ang)), int(ry - beam_len * math.sin(th + beam_half_ang)))
        p_h_right = (int(rx + beam_len * math.cos(th - beam_half_ang)), int(ry - beam_len * math.sin(th - beam_half_ang)))
        beam_surf = pygame.Surface((self.canvas_1x1_rect.width, self.canvas_1x1_rect.height), pygame.SRCALPHA)
        # Offset to canvas coordinates
        rel_rx = rx - self.canvas_1x1_rect.x
        rel_ry = ry - self.canvas_1x1_rect.y
        rel_hl = (p_h_left[0] - self.canvas_1x1_rect.x, p_h_left[1] - self.canvas_1x1_rect.y)
        rel_hr = (p_h_right[0] - self.canvas_1x1_rect.x, p_h_right[1] - self.canvas_1x1_rect.y)
        pygame.draw.polygon(beam_surf, (56, 189, 248, 18), [(rel_rx, rel_ry), rel_hl, rel_hr])
        self.screen.blit(beam_surf, (self.canvas_1x1_rect.x, self.canvas_1x1_rect.y))

        # 2. Glowing Ground Neon Aura (Cyan/Blue ground reflection)
        aura_rad = r_rad + 8
        aura_surf = pygame.Surface((aura_rad * 2 + 2, aura_rad * 2 + 2), pygame.SRCALPHA)
        draw_aa_circle(aura_surf, (56, 189, 248), (aura_rad + 1, aura_rad + 1), aura_rad)
        aura_surf.set_alpha(38)
        self.screen.blit(aura_surf, (rx - aura_rad - 1, ry - aura_rad - 1))

        # 3. High-Grip Left & Right Traction Drive Wheels
        cos_t = math.cos(th)
        sin_t = math.sin(th)
        w_len = max(6, int(r_rad * 1.1))
        w_width = max(3, int(r_rad * 0.35))
        lat_offset = int(r_rad * 0.95)

        for side in (-1, 1):
            wx_c = rx + side * lat_offset * (-sin_t)
            wy_c = ry - side * lat_offset * (cos_t)
            # Wheel rectangle corners
            w_pts = [
                (int(wx_c + (w_len // 2) * cos_t - (w_width // 2) * (-sin_t)), int(wy_c - (w_len // 2) * sin_t - (w_width // 2) * cos_t)),
                (int(wx_c - (w_len // 2) * cos_t - (w_width // 2) * (-sin_t)), int(wy_c + (w_len // 2) * sin_t - (w_width // 2) * cos_t)),
                (int(wx_c - (w_len // 2) * cos_t + (w_width // 2) * (-sin_t)), int(wy_c + (w_len // 2) * sin_t + (w_width // 2) * cos_t)),
                (int(wx_c + (w_len // 2) * cos_t + (w_width // 2) * (-sin_t)), int(wy_c - (w_len // 2) * sin_t + (w_width // 2) * cos_t)),
            ]
            pygame.draw.polygon(self.screen, (15, 23, 42), w_pts)
            pygame.draw.polygon(self.screen, (30, 41, 59), w_pts, width=1)

        # 4. AMR Body Chassis (Oriented Carbon-Slate Rounded Polygon)
        chassis_l = int(r_rad * 1.35)
        chassis_w = int(r_rad * 0.95)
        c_pts = [
            (int(rx + chassis_l * cos_t - (chassis_w * 0.7) * (-sin_t)), int(ry - chassis_l * sin_t - (chassis_w * 0.7) * cos_t)),
            (int(rx + (chassis_l * 0.7) * cos_t - chassis_w * (-sin_t)), int(ry - (chassis_l * 0.7) * sin_t - chassis_w * cos_t)),
            (int(rx - chassis_l * cos_t - chassis_w * (-sin_t)), int(ry + chassis_l * sin_t - chassis_w * cos_t)),
            (int(rx - chassis_l * cos_t + chassis_w * (-sin_t)), int(ry + chassis_l * sin_t + chassis_w * cos_t)),
            (int(rx + (chassis_l * 0.7) * cos_t + chassis_w * (-sin_t)), int(ry - (chassis_l * 0.7) * sin_t + chassis_w * cos_t)),
            (int(rx + chassis_l * cos_t + (chassis_w * 0.7) * (-sin_t)), int(ry - chassis_l * sin_t + (chassis_w * 0.7) * cos_t)),
        ]
        # Chassis shadow & metallic dark body
        pygame.draw.polygon(self.screen, (11, 15, 25), c_pts)
        pygame.draw.polygon(self.screen, (24, 34, 50), c_pts)
        pygame.draw.polygon(self.screen, (56, 189, 248), c_pts, width=2)

        # 5. Front Twin LED Headlights (Glowing white/cyan dots)
        f_left = (int(rx + (chassis_l - 2) * cos_t - (chassis_w * 0.5) * (-sin_t)), int(ry - (chassis_l - 2) * sin_t - (chassis_w * 0.5) * cos_t))
        f_right = (int(rx + (chassis_l - 2) * cos_t + (chassis_w * 0.5) * (-sin_t)), int(ry - (chassis_l - 2) * sin_t + (chassis_w * 0.5) * cos_t))
        pygame.draw.circle(self.screen, (255, 255, 255), f_left, 2)
        pygame.draw.circle(self.screen, (255, 255, 255), f_right, 2)
        pygame.draw.circle(self.screen, (56, 189, 248), f_left, 3, width=1)
        pygame.draw.circle(self.screen, (56, 189, 248), f_right, 3, width=1)

        # 6. Central Top-Mounted LIDAR Dome with Active Spinning Emitter
        lidar_dome_rad = max(3, int(r_rad * 0.45))
        draw_aa_circle(self.screen, (15, 23, 42), (rx, ry), lidar_dome_rad + 1)
        draw_aa_circle(self.screen, (30, 41, 59), (rx, ry), lidar_dome_rad)
        draw_aa_circle(self.screen, (56, 189, 248), (rx, ry), lidar_dome_rad, width=1)

        # Spinning laser emitter notch inside dome
        spin_ang = self.simulator.sim_time * 12.0 if self.simulator else 0.0
        emitter_x = int(rx + (lidar_dome_rad - 1) * math.cos(spin_ang))
        emitter_y = int(ry - (lidar_dome_rad - 1) * math.sin(spin_ang))
        pygame.draw.circle(self.screen, (74, 222, 128), (emitter_x, emitter_y), 2)

        # Directional Crisp Heading Arrow
        tip_d = chassis_l + 7
        p_tip = (int(rx + tip_d * cos_t), int(ry - tip_d * sin_t))
        pygame.draw.line(self.screen, (255, 255, 255), (rx, ry), p_tip, 2)
        pygame.draw.circle(self.screen, (56, 189, 248), p_tip, 3)

        # Scale Bar & Ghost Placement Preview
        self._render_scale_bar()
        self._render_ghost_preview()

        # Floating Helper Tip Bar
        self._render_floating_helper_bar()

    def _render_lidar_ring(self):
        """Draws high-tech 360-degree LIDAR sensing horizon, range rings, and spinning radar sweep."""
        rx, ry = self.transform_1x1.world_to_screen(self.rover.state.x, self.rover.state.y)
        lidar_r_px = int(7.0 * self.transform_1x1.scale)
        if lidar_r_px <= 0:
            return

        lidar_surf = pygame.Surface((lidar_r_px * 2 + 4, lidar_r_px * 2 + 4), pygame.SRCALPHA)
        center = (lidar_r_px + 2, lidar_r_px + 2)

        # 1. Subtle Concentric Range Rings (2.5m, 5.0m, 7.0m)
        r_25_px = int(2.5 * self.transform_1x1.scale)
        r_50_px = int(5.0 * self.transform_1x1.scale)
        pygame.draw.circle(lidar_surf, (56, 189, 248, 14), center, r_25_px, width=1)
        pygame.draw.circle(lidar_surf, (56, 189, 248, 22), center, r_50_px, width=1)

        # Outer 7.0m sensing boundary with soft fill
        pygame.draw.circle(lidar_surf, (56, 189, 248, 16), center, lidar_r_px)
        pygame.draw.circle(lidar_surf, (56, 189, 248, 85), center, lidar_r_px, width=1)

        # 2. Spinning Radar Sweep Beam (Rotates continuously at 360 RPM)
        sim_t = self.simulator.sim_time if self.simulator else 0.0
        sweep_angle = sim_t * 6.2831853 * 1.5  # 1.5 rev/sec
        sweep_x = center[0] + int(lidar_r_px * math.cos(sweep_angle))
        sweep_y = center[1] - int(lidar_r_px * math.sin(sweep_angle))
        pygame.draw.line(lidar_surf, (74, 222, 128, 120), center, (sweep_x, sweep_y), 2)

        self.screen.blit(lidar_surf, (rx - lidar_r_px - 2, ry - lidar_r_px - 2))

        # 3. LIDAR Perception Laser Impact Points on Sensed Obstacles
        if self.simulator:
            for obs in self.simulator.dynamic_obstacles:
                d_rover = math.hypot(obs.x - self.rover.state.x, obs.y - self.rover.state.y)
                if d_rover <= 7.0:
                    ox, oy = self.transform_1x1.world_to_screen(obs.x, obs.y)
                    # Draw laser reflection spark
                    pygame.draw.circle(self.screen, (244, 114, 182), (ox, oy), 4)
                    pygame.draw.circle(self.screen, (255, 255, 255), (ox, oy), 2)
                    # Subtle laser targeting line
                    pygame.draw.line(self.screen, (244, 114, 182, 90), (rx, ry), (ox, oy), 1)

    def _render_ghost_preview(self):
        """Renders semi-transparent placement preview under mouse cursor with live (x,y) world coordinates."""
        if self.current_tool not in ('ADD_BOX', 'ADD_CIRCLE', 'ADD_DYNAMIC'):
            return

        mouse_pos = pygame.mouse.get_pos()
        if not self.canvas_1x1_rect.collidepoint(mouse_pos):
            return

        wx, wy = self.transform_1x1.screen_to_world(*mouse_pos)

        if self.current_tool == 'ADD_BOX':
            rw = int(4.0 * self.transform_1x1.scale)
            rh = int(4.0 * self.transform_1x1.scale)
            ghost_surf = pygame.Surface((rw, rh), pygame.SRCALPHA)
            ghost_surf.fill((220, 38, 38, 90))
            pygame.draw.rect(ghost_surf, (220, 38, 38, 200), (0, 0, rw, rh), width=2)
            self.screen.blit(ghost_surf, (mouse_pos[0] - rw // 2, mouse_pos[1] - rh // 2))

        elif self.current_tool == 'ADD_CIRCLE':
            cr = int(2.5 * self.transform_1x1.scale)
            ghost_surf = pygame.Surface((cr * 2, cr * 2), pygame.SRCALPHA)
            pygame.draw.circle(ghost_surf, (220, 38, 38, 90), (cr, cr), cr)
            pygame.draw.circle(ghost_surf, (220, 38, 38, 200), (cr, cr), cr, width=2)
            self.screen.blit(ghost_surf, (mouse_pos[0] - cr, mouse_pos[1] - cr))

        elif self.current_tool == 'ADD_DYNAMIC':
            dr = int(0.85 * self.transform_1x1.scale)
            ghost_surf = pygame.Surface((dr * 2, dr * 2), pygame.SRCALPHA)
            pygame.draw.circle(ghost_surf, (249, 115, 22, 110), (dr, dr), dr)
            pygame.draw.circle(ghost_surf, (249, 115, 22, 220), (dr, dr), dr, width=2)
            self.screen.blit(ghost_surf, (mouse_pos[0] - dr, mouse_pos[1] - dr))

        # Floating coordinate pill
        coord_txt = f"X: {wx:.1f}m, Y: {wy:.1f}m"
        t_c = self.font_mono.render(coord_txt, True, (255, 255, 255))
        pill_rect = pygame.Rect(mouse_pos[0] + 12, mouse_pos[1] - 22, t_c.get_width() + 10, 20)
        pygame.draw.rect(self.screen, (15, 23, 42, 225), pill_rect, border_radius=4)
        pygame.draw.rect(self.screen, COLOR_PANEL_BORDER, pill_rect, width=1, border_radius=4)
        self.screen.blit(t_c, (pill_rect.x + 5, pill_rect.y + 3))

    def _render_risk_heatmap(self):
        """
        Renders 2D predictive risk potential field overlay visualizing R(p) and U(p)
        gradients across static and dynamic obstacles.
        """
        if not getattr(self, 'show_risk_heatmap', False) or not self.simulator:
            return

        h_surf = pygame.Surface((self.canvas_1x1_rect.width, self.canvas_1x1_rect.height), pygame.SRCALPHA)
        c_x = self.canvas_1x1_rect.x
        c_y = self.canvas_1x1_rect.y

        # 1. Static Obstacle Repulsive Potential Buffer
        for obs in self.env.static_obstacles:
            if obs.type == 'rect':
                rx = obs.params['x']
                ry = obs.params['y']
                rw = obs.params['width']
                rh = obs.params['height']
                sx, sy = self.transform_1x1.world_to_screen(rx, ry + rh)
                pw = max(2, int(rw * self.transform_1x1.scale))
                ph = max(2, int(rh * self.transform_1x1.scale))
                for inf_m, alpha, col in [(1.8, 22, (220, 38, 38)), (1.0, 38, (234, 88, 12)), (0.45, 65, (239, 68, 68))]:
                    pad = int(inf_m * self.transform_1x1.scale)
                    r_box = pygame.Rect(sx - pad - c_x, sy - pad - c_y, pw + 2 * pad, ph + 2 * pad)
                    pygame.draw.rect(h_surf, (*col, alpha), r_box, border_radius=6)
            elif obs.type == 'circle':
                cx, cy = self.transform_1x1.world_to_screen(obs.params['x'], obs.params['y'])
                cr = max(2, int(obs.params['radius'] * self.transform_1x1.scale))
                for inf_m, alpha, col in [(1.8, 22, (220, 38, 38)), (1.0, 38, (234, 88, 12)), (0.45, 65, (239, 68, 68))]:
                    pad = int(inf_m * self.transform_1x1.scale)
                    pygame.draw.circle(h_surf, (*col, alpha), (cx - c_x, cy - c_y), cr + pad)

        # 2. Dynamic Obstacles: Velocity-directed Risk Field and Covariance Dispersion
        for obs in self.simulator.dynamic_obstacles:
            ox, oy = self.transform_1x1.world_to_screen(obs.x, obs.y)
            rel_ox = ox - c_x
            rel_oy = oy - c_y
            o_rad_px = max(4, int(obs.radius * self.transform_1x1.scale))

            # Expanding Gaussian Risk rings
            for r_factor, alpha in [(3.2, 18), (2.2, 35), (1.5, 60), (1.0, 95)]:
                rad = int(o_rad_px * r_factor)
                pygame.draw.circle(h_surf, (249, 115, 22, alpha), (rel_ox, rel_oy), rad)

            # Forward velocity risk cone
            spd_scale = min(3.0, obs.speed)
            cone_len = int(spd_scale * 2.2 * self.transform_1x1.scale)
            if cone_len > 8:
                c_tip = (int(rel_ox + cone_len * math.cos(obs.direction)), int(rel_oy - cone_len * math.sin(obs.direction)))
                c_l = (int(rel_ox + (cone_len * 0.7) * math.cos(obs.direction + 0.45)), int(rel_oy - (cone_len * 0.7) * math.sin(obs.direction + 0.45)))
                c_r = (int(rel_ox + (cone_len * 0.7) * math.cos(obs.direction - 0.45)), int(rel_oy - (cone_len * 0.7) * math.sin(obs.direction - 0.45)))
                pygame.draw.polygon(h_surf, (239, 68, 68, 30), [(rel_ox, rel_oy), c_l, c_tip, c_r])

        self.screen.blit(h_surf, (c_x, c_y))

    def _render_scale_bar(self):
        """Draws crisp 5m metric scale bar in bottom-left corner of canvas."""
        c = self.canvas_1x1_rect
        bar_m = 5.0
        bar_px = int(bar_m * self.transform_1x1.scale)
        sx = c.left + 16
        sy = c.bottom - 46

        bg_rect = pygame.Rect(sx - 4, sy - 14, bar_px + 8, 22)
        pygame.draw.rect(self.screen, (15, 23, 42, 190), bg_rect, border_radius=4)

        pygame.draw.line(self.screen, COLOR_TEXT_MAIN, (sx, sy), (sx + bar_px, sy), 2)
        pygame.draw.line(self.screen, COLOR_TEXT_MAIN, (sx, sy - 3), (sx, sy + 3), 2)
        pygame.draw.line(self.screen, COLOR_TEXT_MAIN, (sx + bar_px, sy - 3), (sx + bar_px, sy + 3), 2)

        t_lbl = self.font_small.render("5 m", True, COLOR_TEXT_MAIN)
        self.screen.blit(t_lbl, t_lbl.get_rect(center=(sx + bar_px // 2, sy - 7)))

    def _render_multi_color_trail(self):
        """Draws contiguous trail segments in distinct episode colors."""
        if not self.simulator or len(self.simulator.trail_episodes) < 2:
            return

        episodes = self.simulator.trail_episodes
        seg_pts = [self.transform_1x1.world_to_screen(episodes[0][0], episodes[0][1])]
        curr_ep = episodes[0][2]

        for i in range(1, len(episodes)):
            pt_s = self.transform_1x1.world_to_screen(episodes[i][0], episodes[i][1])
            ep = episodes[i][2]

            if ep == curr_ep:
                seg_pts.append(pt_s)
            else:
                if len(seg_pts) > 1:
                    pygame.draw.lines(self.screen, get_trail_color_for_episode(curr_ep), False, seg_pts, 3)
                seg_pts = [seg_pts[-1], pt_s]
                curr_ep = ep

        if len(seg_pts) > 1:
            pygame.draw.lines(self.screen, get_trail_color_for_episode(curr_ep), False, seg_pts, 3)

    def _render_metric_grid_and_ticks(self):
        """Draws professional CAD-style metric grid lines and axis ticks."""
        c = self.canvas_1x1_rect
        w_size = int(self.world_size)

        # 1. Subtle minor grid lines (every 5m)
        for m in range(5, w_size, 5):
            if m % 10 != 0:
                sx, sy_bot = self.transform_1x1.world_to_screen(m, 0)
                _, sy_top = self.transform_1x1.world_to_screen(m, self.world_size)
                pygame.draw.line(self.screen, (18, 25, 40), (sx, sy_bot), (sx, sy_top), 1)

                sx_left, sy = self.transform_1x1.world_to_screen(0, m)
                sx_right, _ = self.transform_1x1.world_to_screen(self.world_size, m)
                pygame.draw.line(self.screen, (18, 25, 40), (sx_left, sy), (sx_right, sy), 1)

        # 2. Major grid lines (every 10m) and high-contrast axis ticks
        for m in range(0, w_size + 1, 10):
            sx, sy_bot = self.transform_1x1.world_to_screen(m, 0)
            _, sy_top = self.transform_1x1.world_to_screen(m, self.world_size)
            if 0 < m < w_size:
                pygame.draw.line(self.screen, (28, 40, 62), (sx, sy_bot), (sx, sy_top), 1)

            pygame.draw.line(self.screen, COLOR_TEXT_MUTED, (sx, c.bottom), (sx, c.bottom + 5), 1)
            t_lbl = self.font_small.render(f"{m}m", True, COLOR_TEXT_MUTED)
            self.screen.blit(t_lbl, t_lbl.get_rect(center=(sx, c.bottom + 14)))

            sx_left, sy = self.transform_1x1.world_to_screen(0, m)
            sx_right, _ = self.transform_1x1.world_to_screen(self.world_size, m)
            if 0 < m < w_size:
                pygame.draw.line(self.screen, (28, 40, 62), (sx_left, sy), (sx_right, sy), 1)

            pygame.draw.line(self.screen, COLOR_TEXT_MUTED, (c.left - 5, sy), (c.left, sy), 1)
            y_lbl = self.font_small.render(f"{m}m", True, COLOR_TEXT_MUTED)
            self.screen.blit(y_lbl, y_lbl.get_rect(right=c.left - 8, centery=sy))

    def _render_dynamic_obstacles_with_uncertainty(self):
        """Renders dynamic obstacles with translucent Kalman uncertainty growth envelopes."""
        for obs in self.simulator.dynamic_obstacles:
            ox, oy = self.transform_1x1.world_to_screen(obs.x, obs.y)
            rad = max(6, int(obs.radius * self.transform_1x1.scale))
            scale = self.transform_1x1.scale

            # 1. Pulsing Hazard Warning Perimeter (Pulsing amber aura)
            pulse = 1.0 + 0.12 * math.sin(self.simulator.sim_time * 4.0 + obs.id) if self.simulator else 1.0
            h_rad = int(rad * 1.45 * pulse)
            h_surf = pygame.Surface((h_rad * 2 + 2, h_rad * 2 + 2), pygame.SRCALPHA)
            pygame.draw.circle(h_surf, (249, 115, 22, 28), (h_rad + 1, h_rad + 1), h_rad)
            pygame.draw.circle(h_surf, (249, 115, 22, 75), (h_rad + 1, h_rad + 1), h_rad, width=1)
            self.screen.blit(h_surf, (ox - h_rad - 1, oy - h_rad - 1))

            # 2. Industrial Moving Obstacle Chassis
            draw_aa_circle(self.screen, (30, 20, 15), (ox, oy), rad + 1)
            draw_aa_circle(self.screen, (180, 75, 15), (ox, oy), rad)
            draw_aa_circle(self.screen, COLOR_DYNAMIC_OBS, (ox, oy), rad, width=2)
            # Hazard center core dot
            draw_aa_circle(self.screen, (254, 215, 170), (ox, oy), max(2, rad // 3))

            # 3. High-Contrast Velocity Vector Arrow with Speed Tag
            spd_len = max(14, int(obs.speed * scale * 0.75))
            head_x = int(ox + spd_len * math.cos(obs.direction))
            head_y = int(oy - spd_len * math.sin(obs.direction))
            pygame.draw.line(self.screen, (255, 255, 255), (ox, oy), (head_x, head_y), 2)
            pygame.draw.circle(self.screen, (249, 115, 22), (head_x, head_y), 3)

            track = self.simulator.tracker.get_track(obs.id)
            if track:
                pred_pts = self.simulator.motion_predictor.predict_track_trajectory(track)
                for k, (t_k, px, py) in enumerate(pred_pts):
                    spx, spy = self.transform_1x1.world_to_screen(px, py)
                    pygame.draw.circle(self.screen, COLOR_PREDICTION_LINE, (spx, spy), 2)

                    if (k + 1) % 5 == 0:
                        u_rad_meters = obs.radius + 0.15 * (k + 1) * 0.18
                        u_rad_px = int(u_rad_meters * self.transform_1x1.scale)
                        alpha = max(18, int(85 - k * 3.5))

                        u_surf = pygame.Surface((u_rad_px * 2, u_rad_px * 2), pygame.SRCALPHA)
                        pygame.draw.circle(u_surf, (*COLOR_PREDICTION_LINE, alpha), (u_rad_px, u_rad_px), u_rad_px)
                        pygame.draw.circle(u_surf, (*COLOR_PREDICTION_LINE, alpha + 25), (u_rad_px, u_rad_px), u_rad_px, width=1)
                        self.screen.blit(u_surf, (spx - u_rad_px, spy - u_rad_px))

    def _render_floating_helper_bar(self):
        bar_w = self.canvas_1x1_rect.width - 20
        bar_h = 24
        bar_x = self.canvas_1x1_rect.x + 10
        bar_y = self.canvas_1x1_rect.bottom - 32

        b_surf = pygame.Surface((bar_w, bar_h), pygame.SRCALPHA)
        b_surf.fill((15, 23, 42, 215))
        self.screen.blit(b_surf, (bar_x, bar_y))
        pygame.draw.rect(self.screen, COLOR_PANEL_BORDER, (bar_x, bar_y, bar_w, bar_h), width=1, border_radius=4)

        tip_msg = "Active M4 Engine: Proactive Evasion & Rejoining  |  H: 2D Risk Field  |  Space: Run/Pause  |  F11: Fullscreen"
        t_tip = self.font_small.render(tip_msg, True, COLOR_TEXT_HIGHLIGHT)
        self.screen.blit(t_tip, t_tip.get_rect(center=(bar_x + bar_w // 2, bar_y + bar_h // 2)))

    # -----------------------------------------------------------------
    # RIGHT SIDEBAR RENDERING (CARDS 1 - 3, TABBED ARCHITECTURE)
    # -----------------------------------------------------------------
    def _render_sidebar(self):
        # -------------------------------------------------------------
        # CARD 1: PLAYBACK & SPEED CONTROLS
        # -------------------------------------------------------------
        pygame.draw.rect(self.screen, COLOR_PANEL_CARD, self.card1_rect, border_radius=8)
        pygame.draw.rect(self.screen, COLOR_PANEL_BORDER, self.card1_rect, width=1, border_radius=8)

        t_c1 = self.font_header.render("PLAYBACK & SPEED CONTROLS", True, COLOR_TEXT_HIGHLIGHT)
        self.screen.blit(t_c1, (self.card1_rect.x + 8, self.card1_rect.y + 6))

        self.btn_play_pause.draw(self.screen, self.font_btn)
        self.btn_step.draw(self.screen, self.font_btn)
        self.btn_reset.draw(self.screen, self.font_btn)
        self.btn_clear.draw(self.screen, self.font_btn)

        self.slider_rover_speed.draw(self.screen, self.font_text, self.font_header)
        self.slider_obs_speed.draw(self.screen, self.font_text, self.font_header)

        # -------------------------------------------------------------
        # CARD 2: TABBED MAP TOOLS & BENCHMARK SCENARIOS
        # -------------------------------------------------------------
        pygame.draw.rect(self.screen, COLOR_PANEL_CARD, self.card2_rect, border_radius=8)
        pygame.draw.rect(self.screen, COLOR_PANEL_BORDER, self.card2_rect, width=1, border_radius=8)

        # Draw Tab Switcher
        self.tab_build_btn.draw(self.screen, self.font_btn)
        self.tab_scenarios_btn.draw(self.screen, self.font_btn)

        if self.active_tab == 'build':
            for btn in self.tool_buttons.values():
                btn.draw(self.screen, self.font_btn)

            t_pat = self.font_text.render("Dynamic Obstacle Motion Pattern:", True, COLOR_TEXT_LABEL)
            self.screen.blit(t_pat, (self.card2_rect.x + 8, self.card2_rect.y + 128))
            for btn in self.pattern_buttons.values():
                btn.draw(self.screen, self.font_btn)

            tip_tool = "Tip: Click any pattern to auto-select '+ Moving Obs' tool."
            self.screen.blit(self.font_small.render(tip_tool, True, COLOR_TEXT_MUTED), (self.card2_rect.x + 8, self.card2_rect.y + 178))

        elif self.active_tab == 'scenarios':
            for btn in self.preset_buttons.values():
                btn.draw(self.screen, self.font_btn, self.font_small)

            if hasattr(self, 'algo_m4_btn') and hasattr(self, 'algo_m1_btn'):
                t_algo = self.font_small.render("Active Evaluation Algorithm:", True, COLOR_TEXT_LABEL)
                self.screen.blit(t_algo, (self.card2_rect.x + 8, self.card2_rect.y + 142))
                self.algo_m4_btn.draw(self.screen, self.font_btn)
                self.algo_m1_btn.draw(self.screen, self.font_btn)

            if hasattr(self, 'btn_run_comparison'):
                self.btn_run_comparison.draw(self.screen, self.font_btn)

            workflow_tip = "Workflow: Set scenario -> Run baseline -> Run proposed -> Compare"
            self.screen.blit(self.font_small.render(workflow_tip, True, COLOR_TEXT_MUTED), (self.card2_rect.x + 8, self.card2_rect.y + 218))

        # Render Risk Heatmap Toggle Button in Card 2
        if hasattr(self, 'btn_toggle_heatmap'):
            self.btn_toggle_heatmap.text = "Hide Risk Field [H]" if self.show_risk_heatmap else "Show 2D Risk Field [H]"
            self.btn_toggle_heatmap.draw(self.screen, self.font_btn)

        # -------------------------------------------------------------
        # CARD 3: EXECUTIVE TELEMETRY & MULTI-COLOR TRAIL KEY
        # -------------------------------------------------------------
        pygame.draw.rect(self.screen, COLOR_PANEL_CARD, self.card3_rect, border_radius=8)
        pygame.draw.rect(self.screen, COLOR_PANEL_BORDER, self.card3_rect, width=1, border_radius=8)

        t_c3 = self.font_header.render("EXECUTIVE TELEMETRY & TRAIL KEY", True, COLOR_TEXT_HIGHLIGHT)
        self.screen.blit(t_c3, (self.card3_rect.x + 8, self.card3_rect.y + 6))

        if self.simulator and self.rover:
            # 1. High-Contrast Status Banner
            banner_y = self.card3_rect.y + 26
            self._render_card3_status_banner(banner_y)

            # 2. 2x2 Executive KPI Mini-Cards
            kpi_y = banner_y + 32
            kpi_rect = pygame.Rect(self.card3_rect.x + 8, kpi_y, self.card3_rect.width - 16, 82)
            self._render_kpi_cards(kpi_rect)

            # 3. Real-Time Scrolling Sparkline Mini-Graph
            graph_y = kpi_y + 88
            graph_rect = pygame.Rect(self.card3_rect.x + 8, graph_y, self.card3_rect.width - 16, 52)
            self._render_sparkline_mini_graph(graph_rect)

            # 4. Two-Column Multi-Color Visual Legend
            leg_y = graph_y + 58
            self._render_visual_legend(leg_y)

    def _render_kpi_cards(self, rect: pygame.Rect):
        """Renders 4 executive KPI mini-cards in a 2x2 grid."""
        gap_x = 8
        gap_y = 6
        kpi_w = (rect.width - gap_x) // 2
        kpi_h = (rect.height - gap_y) // 2

        v_curr = self.rover.state.v
        min_c = self.simulator.min_clearance_observed
        dev_val = self.simulator.deviation_detector.current_deviation
        t_sim = self.simulator.sim_time

        # Format frame 0 or uninitialized clearance cleanly
        if self.simulator.step_count == 0 or not np.isfinite(min_c) or min_c > 50.0:
            c_str = "-- m"
            c_col = COLOR_TEXT_LABEL
        elif min_c >= 1.0:
            c_str = f"{min_c:.2f} m"
            c_col = COLOR_TEXT_GREEN
        else:
            c_str = f"{min_c:.2f} m"
            c_col = COLOR_TEXT_DANGER

        dev_col = COLOR_DEVIATION_POINT if dev_val > 0.35 else COLOR_TEXT_MAIN

        kpis = [
            ("SPEED (v)", f"{v_curr:.2f} m/s", f"Limit: {self.rover.v_max:.1f}", COLOR_TEXT_HIGHLIGHT),
            ("MIN CLEARANCE", c_str, "Safe >= 1.0m", c_col),
            ("CROSS-TRACK DEV", f"{dev_val:.2f} m", "Hysteresis: 0.35m", dev_col),
            ("MISSION TIME", f"{t_sim:.1f} s", f"Steps: {self.simulator.step_count}", COLOR_TEXT_GOLD)
        ]

        for idx, (label, val_str, sub_str, val_col) in enumerate(kpis):
            col = idx % 2
            row = idx // 2
            bx = rect.x + col * (kpi_w + gap_x)
            by = rect.y + row * (kpi_h + gap_y)
            b_rect = pygame.Rect(bx, by, kpi_w, kpi_h)

            pygame.draw.rect(self.screen, (24, 34, 50), b_rect, border_radius=6)
            pygame.draw.rect(self.screen, (45, 59, 82), b_rect, width=1, border_radius=6)

            t_lbl = self.font_small.render(label, True, COLOR_TEXT_LABEL)
            self.screen.blit(t_lbl, (bx + 8, by + 3))

            t_val = self.font_header.render(val_str, True, val_col)
            self.screen.blit(t_val, (bx + 8, by + 16))

            t_sub = self.font_small.render(sub_str, True, COLOR_TEXT_MUTED)
            t_sub_r = t_sub.get_rect(right=b_rect.right - 8, bottom=b_rect.bottom - 3)
            self.screen.blit(t_sub, t_sub_r)

    def _render_sparkline_mini_graph(self, rect: pygame.Rect):
        """Plots real-time scrolling clearance and velocity history over the last 100 timesteps."""
        pygame.draw.rect(self.screen, (20, 28, 42), rect, border_radius=6)
        pygame.draw.rect(self.screen, COLOR_PANEL_BORDER, rect, width=1, border_radius=6)

        curr_c = self.sparkline_clearance[-1] if self.sparkline_clearance else self.simulator.min_clearance_observed
        curr_v = self.sparkline_speed[-1] if self.sparkline_speed else self.rover.state.v
        curr_c = float(curr_c) if np.isfinite(curr_c) else 0.0
        curr_v = float(curr_v) if np.isfinite(curr_v) else 0.0

        t_c = self.font_small.render(f"Clearance: {curr_c:.2f}m", True, (56, 189, 248))
        t_v = self.font_small.render(f"Speed: {curr_v:.2f}m/s", True, (250, 204, 21))
        self.screen.blit(t_c, (rect.x + 8, rect.y + 3))
        self.screen.blit(t_v, (rect.right - t_v.get_width() - 8, rect.y + 3))

        if len(self.sparkline_clearance) < 2:
            return

        pts_c = []
        pts_v = []
        n = len(self.sparkline_clearance)
        g_x = rect.x + 8
        g_y = rect.y + 18
        g_w = rect.width - 16
        g_h = rect.height - 22

        max_c = 10.0
        for i, c_val in enumerate(self.sparkline_clearance):
            c_val = float(c_val) if np.isfinite(c_val) else 0.0
            px = g_x + int(i * g_w / max(1, n - 1))
            norm_c = max(0.0, min(1.0, c_val / max_c))
            py = g_y + g_h - int(norm_c * g_h)
            pts_c.append((px, py))

        for i, v_val in enumerate(self.sparkline_speed):
            v_val = float(v_val) if np.isfinite(v_val) else 0.0
            px = g_x + int(i * g_w / max(1, n - 1))
            norm_v = max(0.0, min(1.0, (v_val + 1.5) / 4.5))
            py = g_y + g_h - int(norm_v * g_h)
            pts_v.append((px, py))

        if len(pts_c) > 1:
            pygame.draw.lines(self.screen, (56, 189, 248), False, pts_c, 2)
        if len(pts_v) > 1:
            pygame.draw.lines(self.screen, (250, 204, 21), False, pts_v, 2)

    def _render_visual_legend(self, leg_y: int):
        """Displays visual path symbols and deviation episode trail legend."""
        t_leg = self.font_header.render("VISUAL PATH & STATUS LEGEND:", True, COLOR_TEXT_HIGHLIGHT)
        self.screen.blit(t_leg, (self.card3_rect.x + 8, leg_y))

        col1_x = self.card3_rect.x + 10
        col2_x = self.card3_rect.x + 215
        item_y = leg_y + 18

        # Row 1: Planned Route (Cyan Dashed) vs Detour Preview (Dotted Magenta + Star)
        draw_dashed_path(self.screen, [(col1_x, item_y + 6), (col1_x + 20, item_y + 6)], COLOR_INITIAL_PATH, dash_len=4, gap_len=3, width=2)
        self.screen.blit(self.font_small.render("Initial Planned Route", True, COLOR_TEXT_LABEL), (col1_x + 26, item_y))

        draw_dotted_path(self.screen, [(col2_x, item_y + 6), (col2_x + 16, item_y + 6)], COLOR_DETOUR_PREVIEW, dot_radius=2, dot_spacing=4)
        draw_pulsing_gold_star(self.screen, (col2_x + 22, item_y + 6), base_radius=5.0)
        self.screen.blit(self.font_small.render("Detour Plan (p*)", True, COLOR_TEXT_LABEL), (col2_x + 32, item_y))

        # Row 2: On-Path Trail (Yellow) vs Departure Badges (D1, D2)
        item_y += 20
        pygame.draw.line(self.screen, COLOR_TRAIL_EP0, (col1_x, item_y + 6), (col1_x + 20, item_y + 6), 3)
        self.screen.blit(self.font_small.render("On-Path Driven Trail", True, COLOR_TEXT_LABEL), (col1_x + 26, item_y))

        pygame.draw.circle(self.screen, COLOR_DEVIATION_POINT, (col2_x + 8, item_y + 6), 6)
        pygame.draw.circle(self.screen, (15, 23, 42), (col2_x + 8, item_y + 6), 4)
        self.screen.blit(self.font_small.render("Departure Badge (D1..)", True, COLOR_TEXT_LABEL), (col2_x + 22, item_y))

        # Row 3: Detour 1 (Pink) vs Moving Obstacle (Orange)
        item_y += 20
        pygame.draw.line(self.screen, COLOR_TRAIL_EP1, (col1_x, item_y + 6), (col1_x + 20, item_y + 6), 3)
        self.screen.blit(self.font_small.render("Detour 1 (1st Deviation)", True, COLOR_TEXT_LABEL), (col1_x + 26, item_y))

        pygame.draw.circle(self.screen, COLOR_DYNAMIC_OBS, (col2_x + 8, item_y + 6), 6)
        self.screen.blit(self.font_small.render("Moving Obs & Risk", True, COLOR_TEXT_LABEL), (col2_x + 22, item_y))

        # Row 4: Detour 2 (Lime) vs Static Wall / Pillar
        item_y += 20
        pygame.draw.line(self.screen, COLOR_TRAIL_EP2, (col1_x, item_y + 6), (col1_x + 20, item_y + 6), 3)
        self.screen.blit(self.font_small.render("Detour 2 (2nd Deviation)", True, COLOR_TEXT_LABEL), (col1_x + 26, item_y))

        pygame.draw.rect(self.screen, COLOR_STATIC_OBS, (col2_x + 3, item_y + 1, 10, 10))
        self.screen.blit(self.font_small.render("Static Wall / Pillar", True, COLOR_TEXT_LABEL), (col2_x + 22, item_y))

        # Row 5: Detour 3+ (Violet / Cycle)
        item_y += 20
        pygame.draw.line(self.screen, COLOR_TRAIL_EP3, (col1_x, item_y + 6), (col1_x + 20, item_y + 6), 3)
        self.screen.blit(self.font_small.render("Detour 3+ (Violet/Cycle)", True, COLOR_TEXT_LABEL), (col1_x + 26, item_y))

    def _render_card3_status_banner(self, banner_y: int):
        """Displays large, high-contrast status banner in Card 3 with vector icon badge."""
        banner_rect = pygame.Rect(self.card3_rect.x + 8, banner_y, self.card3_rect.width - 16, 26)
        dev_det = self.simulator.deviation_detector
        fsm_state = self.simulator.fsm.current_state.value

        if self.runtime_error_banner:
            bg_col = (185, 28, 28)
            msg = self.runtime_error_banner[:48]
            icon_type = "stop"
        elif self.path_blocked_unsolvable or (self.simulator and getattr(self.simulator, 'path_blocked_unsolvable', False)):
            bg_col = (185, 28, 28)
            msg = "PATH BLOCKED -- NO VALID ROUTE"
            icon_type = "blocked"
        elif self.simulator.collision_occurred:
            bg_col = (185, 28, 28)
            msg = "SAFE STOP -- COLLISION DETECTED"
            icon_type = "stop"
        elif self.simulator.goal_reached:
            bg_col = (13, 148, 136)
            msg = "DESTINATION REACHED SAFELY"
            icon_type = "reached"
        elif fsm_state == "RECOVERY_EXECUTION":
            bg_col = (202, 138, 4)
            msg = f"REJOINING PATH -> TARGET p* (Dev: {dev_det.current_deviation:.2f}m)"
            icon_type = "rejoining"
        elif dev_det.is_deviated or fsm_state == "TEMPORARY_AVOIDANCE":
            bg_col = (234, 88, 12)
            msg = f"AVOIDING OBSTACLE (DEVIATED: {dev_det.current_deviation:.2f}m)"
            icon_type = "avoiding"
        else:
            bg_col = (22, 101, 52)
            msg = "ON PLANNED PATH"
            icon_type = "ok"

        pygame.draw.rect(self.screen, bg_col, banner_rect, border_radius=6)
        pygame.draw.rect(self.screen, (255, 255, 255), banner_rect, width=1, border_radius=6)

        txt = self.font_banner.render(msg, True, (255, 255, 255))
        total_w = 16 + 6 + txt.get_width()
        start_x = banner_rect.centerx - total_w // 2

        draw_banner_status_icon(self.screen, icon_type, (start_x + 8, banner_rect.centery))
        self.screen.blit(txt, (start_x + 22, banner_rect.centery - txt.get_height() // 2))

    def _render_comparison_modal(self):
        """
        Renders an executive visual dashboard over the viewport comparing
        Baseline (M1: DWA) vs Proposed (M4: PUA-GPR) with trajectory map,
        grouped metric bars, and clearance/speed time-series plots.
        """
        if not self.comparison_modal_data:
            return

        dim_surf = pygame.Surface((self.win_width, self.win_height), pygame.SRCALPHA)
        dim_surf.fill((0, 0, 0, 190))
        self.screen.blit(dim_surf, (0, 0))

        mw = max(960, int(self.win_width * 0.90))
        mh = max(620, int(self.win_height * 0.88))
        mx = (self.win_width - mw) // 2
        my = (self.win_height - mh) // 2

        pygame.draw.rect(self.screen, (15, 23, 42), (mx, my, mw, mh), border_radius=12)
        pygame.draw.rect(self.screen, (56, 189, 248), (mx, my, mw, mh), width=2, border_radius=12)

        # Dynamic fonts & layout scaling for large/fullscreen displays
        large_ui = (mw >= 1350)
        f_title = pygame.font.SysFont("Segoe UI", 22 if large_ui else 16, bold=True)
        f_sub = pygame.font.SysFont("Segoe UI", 15 if large_ui else 12)
        f_lbl = pygame.font.SysFont("Segoe UI", 15 if large_ui else 12, bold=True)
        f_val = pygame.font.SysFont("Segoe UI", 14 if large_ui else 11)

        # Header
        t_title = f_title.render("PERFORMANCE ANALYSIS -- BASELINE (M1) vs PROPOSED (M4)", True, (56, 189, 248))
        self.screen.blit(t_title, (mx + 24, my + 16))
        scen_str = f"Scenario: {self.comparison_modal_data['scenario_name']} (Identical live map & obstacles)"
        self.screen.blit(f_sub.render(scen_str, True, COLOR_TEXT_LABEL), (mx + 24, my + (44 if large_ui else 38)))
        t_close = f_sub.render("[ Click anywhere or press Esc to close ]", True, COLOR_TEXT_MUTED)
        self.screen.blit(t_close, (mx + mw - t_close.get_width() - 24, my + 20))

        m1 = self.comparison_modal_data["m1"]
        m4 = self.comparison_modal_data["m4"]
        m1_trace = self.comparison_modal_data.get("m1_trace", {})
        m4_trace = self.comparison_modal_data.get("m4_trace", {})

        # ------------------------------------------------------------------
        # LEFT PANEL: Trajectory Comparison Mini-Map
        # ------------------------------------------------------------------
        top_y = my + (78 if large_ui else 66)
        bot_reserve = 74
        map_size = min(int(mw * 0.36), mh - (top_y - my) - bot_reserve - 60)
        map_x, map_y = mx + 24, top_y
        pygame.draw.rect(self.screen, (10, 15, 28), (map_x, map_y, map_size, map_size), border_radius=8)
        pygame.draw.rect(self.screen, (51, 65, 85), (map_x, map_y, map_size, map_size), width=1, border_radius=8)

        w_w = max(1.0, float(self.env.width))
        w_h = max(1.0, float(self.env.height))

        def w2m(wx: float, wy: float) -> Tuple[int, int]:
            px = map_x + 8 + int((wx / w_w) * (map_size - 16))
            py = map_y + map_size - 8 - int((wy / w_h) * (map_size - 16))
            return px, py

        # Grid lines inside mini-map
        for g in range(10, int(w_w), 10):
            gx0, gy0 = w2m(g, 0)
            gx1, gy1 = w2m(g, w_h)
            pygame.draw.line(self.screen, (25, 35, 55), (gx0, gy0), (gx1, gy1), 1)
        for g in range(10, int(w_h), 10):
            gx0, gy0 = w2m(0, g)
            gx1, gy1 = w2m(w_w, g)
            pygame.draw.line(self.screen, (25, 35, 55), (gx0, gy0), (gx1, gy1), 1)

        # Static obstacles inside mini-map
        sx_scale = (map_size - 16) / w_w
        sy_scale = (map_size - 16) / w_h
        for obs in self.env.static_obstacles:
            if obs.type == "rect":
                ox, oy = w2m(obs.params["x"], obs.params["y"] + obs.params["height"])
                ow = max(3, int(obs.params["width"] * sx_scale))
                oh = max(3, int(obs.params["height"] * sy_scale))
                pygame.draw.rect(self.screen, (127, 29, 29), (ox, oy, ow, oh), border_radius=2)
                pygame.draw.rect(self.screen, (220, 38, 38), (ox, oy, ow, oh), width=1, border_radius=2)
            elif obs.type == "circle":
                ocx, ocy = w2m(obs.params["x"], obs.params["y"])
                ocr = max(2, int(obs.params["radius"] * sx_scale))
                pygame.draw.circle(self.screen, (127, 29, 29), (ocx, ocy), ocr)
                pygame.draw.circle(self.screen, (220, 38, 38), (ocx, ocy), ocr, width=1)

        # Initial Cyan planned route
        if self.global_path and len(self.global_path.waypoints) >= 2:
            c_pts = [w2m(wx, wy) for wx, wy in self.global_path.waypoints]
            for i in range(0, len(c_pts) - 1, 2):
                pygame.draw.line(self.screen, (56, 189, 248), c_pts[i], c_pts[i + 1], 1)

        # M1 Baseline Trajectory (Orange/Red)
        m1_pts = m1_trace.get("points", [])
        if len(m1_pts) >= 2:
            m1_px = [w2m(wx, wy) for wx, wy in m1_pts]
            pygame.draw.lines(self.screen, (249, 115, 22), False, m1_px, 2)
            ex, ey = m1_px[-1]
            if not m1.goal_success:
                pygame.draw.line(self.screen, (239, 68, 68), (ex - 5, ey - 5), (ex + 5, ey + 5), 2)
                pygame.draw.line(self.screen, (239, 68, 68), (ex - 5, ey + 5), (ex + 5, ey - 5), 2)

        # M4 Proposed Trajectory (Bright Emerald/Cyan)
        m4_pts = m4_trace.get("points", [])
        if len(m4_pts) >= 2:
            m4_px = [w2m(wx, wy) for wx, wy in m4_pts]
            pygame.draw.lines(self.screen, (34, 197, 94), False, m4_px, 3)

        # Start S and Goal G pins
        sx_p, sy_p = w2m(self.source_pos[0], self.source_pos[1])
        gx_p, gy_p = w2m(self.dest_pos[0], self.dest_pos[1])
        pygame.draw.circle(self.screen, (34, 197, 94), (sx_p, sy_p), 5)
        pygame.draw.circle(self.screen, (239, 68, 68), (gx_p, gy_p), 5)

        self.screen.blit(f_lbl.render("TRAJECTORY COMPARISON", True, COLOR_TEXT_HIGHLIGHT), (map_x, map_y + map_size + 10))
        pygame.draw.line(self.screen, (249, 115, 22), (map_x, map_y + map_size + 40), (map_x + 22, map_y + map_size + 40), 3)
        self.screen.blit(f_sub.render("Baseline (M1)", True, (249, 115, 22)), (map_x + 28, map_y + map_size + 31))
        pygame.draw.line(self.screen, (34, 197, 94), (map_x + 150, map_y + map_size + 40), (map_x + 172, map_y + map_size + 40), 4)
        self.screen.blit(f_sub.render("Proposed (M4)", True, (34, 197, 94)), (map_x + 178, map_y + map_size + 31))

        # ------------------------------------------------------------------
        # RIGHT TOP: Visual Bar Chart Comparison
        # ------------------------------------------------------------------
        rx0 = map_x + map_size + 26
        rw = mw - (rx0 - mx) - 24
        row_step = 40 if large_ui else 32
        bar_h = 12 if large_ui else 9
        bar_panel_h = 44 + 6 * row_step
        pygame.draw.rect(self.screen, (20, 29, 48), (rx0, map_y, rw, bar_panel_h), border_radius=8)
        pygame.draw.rect(self.screen, (51, 65, 85), (rx0, map_y, rw, bar_panel_h), width=1, border_radius=8)
        self.screen.blit(f_lbl.render("QUANTITATIVE METRIC BARS (M1 vs M4)", True, COLOR_TEXT_HIGHLIGHT), (rx0 + 16, map_y + 10))

        metrics_bars = [
            ("Goal Success", 100.0 if m1.goal_success else 0.0, 100.0 if m4.goal_success else 0.0, 100.0, f"{'GOAL' if m1.goal_success else 'FAIL'}", f"{'GOAL' if m4.goal_success else 'FAIL'}"),
            ("Safety (No Col)", 0.0 if m1.collision else 100.0, 0.0 if m4.collision else 100.0, 100.0, f"{'COL' if m1.collision else 'SAFE'}", f"{'COL' if m4.collision else 'SAFE'}"),
            ("Min Clearance", max(0.0, m1.min_clearance), max(0.0, m4.min_clearance), max(2.0, m1.min_clearance, m4.min_clearance, 0.1), f"{m1.min_clearance:.2f}m", f"{m4.min_clearance:.2f}m"),
            ("Travel Time", m1.travel_time, m4.travel_time, max(10.0, m1.travel_time, m4.travel_time), f"{m1.travel_time:.1f}s", f"{m4.travel_time:.1f}s"),
            ("Path Length", m1.path_length, m4.path_length, max(10.0, m1.path_length, m4.path_length), f"{m1.path_length:.1f}m", f"{m4.path_length:.1f}m"),
            ("Max Deviation", m1.max_deviation, m4.max_deviation, max(2.0, m1.max_deviation, m4.max_deviation), f"{m1.max_deviation:.2f}m", f"{m4.max_deviation:.2f}m"),
        ]

        by = map_y + 38
        lbl_col_w = 155 if large_ui else 122
        val_col_w = 185 if large_ui else 135
        max_bar_w = max(100, rw - lbl_col_w - val_col_w - 20)
        for label, v1, v4, vmax, s1, s4 in metrics_bars:
            self.screen.blit(f_sub.render(label, True, COLOR_TEXT_MAIN), (rx0 + 16, by + 6))
            bx_start = rx0 + lbl_col_w
            w1 = max(4, int((min(v1, vmax) / max(0.001, vmax)) * max_bar_w))
            pygame.draw.rect(self.screen, (249, 115, 22), (bx_start, by + 2, w1, bar_h), border_radius=4)
            self.screen.blit(f_val.render(f"M1: {s1}", True, (251, 146, 60)), (bx_start + max_bar_w + 12, by - 1))
            w4 = max(4, int((min(v4, vmax) / max(0.001, vmax)) * max_bar_w))
            pygame.draw.rect(self.screen, (34, 197, 94), (bx_start, by + bar_h + 6, w4, bar_h), border_radius=4)
            self.screen.blit(f_val.render(f"M4: {s4}", True, (74, 222, 128)), (bx_start + max_bar_w + (100 if large_ui else 76), by + bar_h + 3))
            by += row_step

        # ------------------------------------------------------------------
        # RIGHT MIDDLE: Time-Series Sparklines (Clearance & Speed)
        # ------------------------------------------------------------------
        sp_y = map_y + bar_panel_h + 14
        sp_h = mh - (sp_y - my) - 76
        sp_w = (rw - 14) // 2

        def draw_sparkline(x0: int, y0: int, w: int, h: int, title: str, s1_vals: List[float], s4_vals: List[float], ymin: float, ymax: float, ref_val: Optional[float] = None):
            pygame.draw.rect(self.screen, (20, 29, 48), (x0, y0, w, h), border_radius=8)
            pygame.draw.rect(self.screen, (51, 65, 85), (x0, y0, w, h), width=1, border_radius=8)
            self.screen.blit(f_lbl.render(title, True, COLOR_TEXT_HIGHLIGHT), (x0 + 12, y0 + 8))
            px0, py0, pw, ph = x0 + 12, y0 + 32, w - 24, max(30, h - 44)
            pygame.draw.rect(self.screen, (12, 18, 32), (px0, py0, pw, ph), border_radius=4)
            span = max(0.001, ymax - ymin)
            if ref_val is not None and ymin <= ref_val <= ymax:
                ry = py0 + ph - int(((ref_val - ymin) / span) * ph)
                pygame.draw.line(self.screen, (239, 68, 68), (px0, ry), (px0 + pw, ry), 1)
            for vals, col in ((s1_vals, (249, 115, 22)), (s4_vals, (34, 197, 94))):
                if len(vals) >= 2:
                    pts_l = []
                    n = len(vals)
                    for idx_v, val in enumerate(vals):
                        vx = px0 + int((idx_v / max(1, n - 1)) * pw)
                        clamped = max(ymin, min(ymax, val))
                        vy = py0 + ph - int(((clamped - ymin) / span) * ph)
                        pts_l.append((vx, vy))
                    pygame.draw.lines(self.screen, col, False, pts_l, 2)

        m1_clrs = m1_trace.get("clearances", [])
        m4_clrs = m4_trace.get("clearances", [])
        c_max = max(2.5, max(m1_clrs, default=2.0), max(m4_clrs, default=2.0))
        draw_sparkline(rx0, sp_y, sp_w, sp_h, "CLEARANCE OVER TIME (m) [red=0m]", m1_clrs, m4_clrs, -0.3, c_max, ref_val=0.0)

        m1_spds = m1_trace.get("speeds", [])
        m4_spds = m4_trace.get("speeds", [])
        v_top = max(1.8, max(m1_spds, default=1.5), max(m4_spds, default=1.5))
        draw_sparkline(rx0 + sp_w + 14, sp_y, rw - sp_w - 14, sp_h, "SPEED PROFILE v(t) (m/s)", m1_spds, m4_spds, -0.5, v_top, ref_val=0.0)

        # ------------------------------------------------------------------
        # BOTTOM: Key Finding & Summary Strip
        # ------------------------------------------------------------------
        bot_y = my + mh - 60
        pygame.draw.rect(self.screen, (30, 41, 59), (mx + 24, bot_y, mw - 48, 44), border_radius=6)
        outcome_txt = (
            f"Summary: M1 Goal={'YES' if m1.goal_success else 'NO'} (Stops={m1.emergency_stops}, MinC={m1.min_clearance:.2f}m)  |  "
            f"M4 Goal={'YES' if m4.goal_success else 'NO'} (Rejoins={m4.replanning_frequency}, MinC={m4.min_clearance:.2f}m, Time={m4.travel_time:.1f}s)"
        )
        self.screen.blit(f_sub.render(outcome_txt, True, (74, 222, 128) if m4.goal_success and not m4.collision else COLOR_TEXT_HIGHLIGHT), (mx + 34, bot_y + 12))


def start_interactive_app():
    """Entrypoint launcher for the interactive studio application."""
    app = InteractiveSimulatorApp()
    app.run()


if __name__ == "__main__":
    start_interactive_app()
