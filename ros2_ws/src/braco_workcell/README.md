# braco_workcell

The lab bench with the braco arm on it, in one URDF/xacro. The one place where the bench's measurements live: the
size of the tables, the gap between them and where the arm stands.

- It is only files: no nodes, no launch, no topics, services or parameters
- It includes [`braco_description`](../braco_description/README.md)'s `braco.urdf.xacro` unchanged and adds the two
  tables as fixed links under the arm's G-base, at the world's origin
- It needs no Gazebo, so the real arm can depend on it

## What is in it

| File | What it is |
|---|---|
| `urdf/workcell.urdf.xacro` | The arm plus `lab_table_left` and `lab_table_right`, and the bench measurements as xacro properties |
| `test/test_workcell.py` | Keeps the model what the bench is (`colcon test --packages-select braco_workcell`) |

## Frames

`world` keeps the meaning it has in `braco_description`: the table surface under the arm's G-base. The tables are
placed around the arm, so goals, the web page and RViz, which give positions in `world`, do not change.

```
world -> g_base -> base_link -> ... -> tool0 -> tcp     (the arm)
         g_base -> lab_table_left                       (the table the arm stands on, y > 0 in the bench)
         g_base -> lab_table_right
```

The tables hang from `g_base`, which is at the origin of `world`, so their poses are their poses in `world`. Not
from `world` itself: Gazebo's Bullet Featherstone physics builds a model as one tree with one link fixed to the world,
and a second one loses its pose (the tables appeared at the origin).

Each table's frame is the centre of its top board. Only the top has a collision box: MoveIt plans around it. The legs
are only a look.

## Arguments

The same as `braco.urdf.xacro`, passed on to the arm: `gripper_actuated`, `gazebo` and `real_arm`. Set at most one of
`gazebo` and `real_arm`.

```bash
xacro $(ros2 pkg prefix braco_workcell)/share/braco_workcell/urdf/workcell.urdf.xacro real_arm:=true
```

## Changing the bench

Measure, then change the properties at the top of `urdf/workcell.urdf.xacro` (with the date and how it was
measured), and run the tests:

```bash
make run CMD='colcon test --base-paths src --packages-select braco_workcell && colcon test-result --verbose'
```
