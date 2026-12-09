"""Check that the scenario contact verdict requires usable evidence."""

from pathlib import Path
import subprocess
import sys

import pytest


HELPER = Path(__file__).with_name("lib_check_contacts.py")


def contact(first, second):
    return (
        'contact {\n'
        f'  collision1 {{\n    name: "{first}"\n  }}\n'
        f'  collision2 {{\n    name: "{second}"\n  }}\n'
        '}\n---\n'
    )


GROUND = contact("x500_companion::base::collision", "ground_plane::link::collision")
OBSTACLE = contact("obstacle::link::collision", "x500_companion::base::collision")
UNRELATED = contact("other_vehicle::base::collision", "ground_plane::link::collision")

# Gazebo prints a nested header before the collision names and a wrench after them.
LIVE_GROUND = """header {
  stamp {
    sec: 14
  }
}
contact {
  header {
    stamp {
      sec: 14
    }
  }
  collision1 {
    id: 7
    name: "ground_plane::link::collision"
  }
  collision2 {
    id: 47
    name: "x500_companion_0::base_link::base_link_collision_3"
  }
  wrench {
    body_1_wrench {
      force {
        z: 2.8
      }
    }
  }
}
"""
LIVE_OBSTACLE = LIVE_GROUND.replace("ground_plane", "obstacle")


@pytest.mark.parametrize(
    ("text", "expected"),
    [
        (GROUND, 0),
        (OBSTACLE, 1),
        (GROUND + OBSTACLE, 1),
        (GROUND + OBSTACLE.removesuffix("}\n---\n"), 1),
        (LIVE_GROUND, 0),
        (LIVE_GROUND + LIVE_OBSTACLE, 1),
        (LIVE_OBSTACLE.removesuffix("}\n"), 1),
        (LIVE_GROUND + LIVE_OBSTACLE.split("  wrench {")[0], 1),
        ("", 3),
        ("statistics: stream initialized\n", 3),
        (GROUND.rsplit("}\n---", 1)[0], 3),
        (UNRELATED, 3),
        (None, 2),
    ],
)
def test_strict_contact_verdict(tmp_path, text, expected):
    capture = tmp_path / "contacts.log"
    if text is not None:
        capture.write_text(text)
    result = subprocess.run(
        [sys.executable, str(HELPER), str(capture), "--expect-nonempty"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == expected, result.stdout + result.stderr


def test_empty_capture_can_be_allowed_explicitly(tmp_path):
    capture = tmp_path / "contacts.log"
    capture.touch()
    result = subprocess.run(
        [sys.executable, str(HELPER), str(capture)],
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0, result.stdout + result.stderr
