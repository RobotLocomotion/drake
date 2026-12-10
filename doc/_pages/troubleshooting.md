---
title: Troubleshooting common problems
layout: page_with_toc
---

{% include toc.md %}
<article class="markdown-body" markdown="1">

This page contains a collection of tips and tricks for resolving common
problems.

# MultibodyPlant

## Parsing {#mbp-parsing}

If you have a model file (e.g., .urdf, .sdf, .xml, etc.) that you are loading into a `MultibodyPlant` using the `Parser` class, and the model is not loading properly, then there are a few useful resources you might consider.

Documentation for the specific XML elements and attributes supported by the parser can be found [here](https://drake.mit.edu/doxygen_cxx/group__multibody__parsing.html).

If you do run into some of the known limitations in Drake's parsing support, you may consider using the [`make_drake_compatible_model`](https://manipulation.mit.edu/python/make_drake_compatible_model.html) tool to convert your model file and assets into a format that Drake can parse. It is available in the [manipulation](https://manipulation.mit.edu/) Python package, and be used via e.g.:
```bash
python3 -m venv venv
venv/bin/pip install manipulation[mesh] --extra-index-url https://drake-packages.csail.mit.edu/whl/nightly/
venv/bin/python -m manipulation.make_drake_compatible_model {input_file} {output_file}
```

## Unconnected QueryObject port {#mbp-unconnected-query-object-port}

The error message will include the message, "The provided context doesn't show a
connection for the plant's query input port."

`MultibodyPlant` ([C++][c_MultibodyPlant], [Python][p_MultibodyPlant])
requires a connection to `SceneGraph` ([C++][c_SceneGraph],
[Python][p_SceneGraph]) in order to evaluate contact via its  `QueryObject`
([C++][c_QueryObject], [Python][p_QueryObject]). Attempts to evaluate output
ports that expose or depend on contact results (the geometric data and/or forces
that arise from the contact between bodies' collision geometries) will fail.
Evaluating the time derivatives (e.g., when running a continuous simulation)
will likewise fail.

The connection can be reported as missing for several reasons:

1. Was a `SceneGraph` instance created and connected?
   - The simplest solution is to use `AddMultibodyPlantSceneGraph()`
     ([C++][c_AddMultibodyPlantSceneGraph],
     [Python][p_AddMultibodyPlantSceneGraph]). It will construct and connect
     the plant and scene graph together for you.
2. Did you provide the right context?
   - You've created and connected the systems in a `Diagram`
     ([C++][c_Diagram], [Python][p_Diagram]) and allocated a `Context`
     ([C++][c_Context], [Python][p_Context]) for the `Diagram`.
   - Make sure you extract the `MultibodyPlant`'s context from the `Diagram`'s
     `Context`. Do not allocate a `Context` directly from the plant. Use
     `System::GetMyContextFromRoot()` ([C++][c_GetMyContextFromRoot],
     [Python][p_GetMyContextFromRoot]) to acquire the plant's `Context` from the
     `Diagram`'s context; this will preserve all of the necessary connections.
     E.g.,

    ```py
      builder = DiagramBuilder()
      # Build plant and scene graph and automatically connect them.
      plant, scene_graph = AddMultibodyPlantSceneGraph(
          builder=builder, time_step=1e-3)
      ...
      diagram = builder.Build()

      # WRONG.  This will create a Context for the plant only (no connected
      # SceneGraph).
      xdot = plant.EvalTimeDerivatives(context=plant.CreateDefaultContext())

      context = diagram.CreateDefaultContext()
      # Extract the plant's context from the diagram's to invoke plant methods.
      plant_context = plant.GetMyContextFromRoot(root_context=context)
      xdot = plant.EvalTimeDerivatives(context=plant_context)
    ```

## Loops in the body-joint graph {#mbp-loops-in-graph}

By default, `MultibodyPlant` automatically models systems for which the bodies
and joints form one or more kinematic loops in the system graph. At
`Finalize()` it breaks each loop by splitting one of the loop's bodies: it adds
a "shadow" copy of that ("primary") body and a weld constraint that holds the
shadow to its primary. A body split by several loops gets a shadow for each,
and its mass properties are divided evenly among the primary and all of its
shadows.

Because of the added weld constraints, loop closure requires a solver that can
process constraints. Discrete-time plants use SAP; continuous-time simulation
requires the CENIC integrator (integration scheme `"cenic"` in a
`SimulatorConfig`). Also call `MultibodyPlant::SetUseSampledOutputPorts(true)`
before `Finalize()` (or set `use_sampled_output_ports: true` in a
`MultibodyPlantConfig`); using CENIC without sampled output ports is
deprecated.

### Assembly

It is possible to build a system that has kinematic loops but which has not yet
been assembled (that is, the weld constraints that close the loops are not
satisfied). An unassembled system can be created with the Drake API or using the
`<drake:independent_frames>` extension to SDFormat's `<joint>` specification.

An unassembled system must be assembled prior to simulating it. That is, a
configuration must be found in which all constraints are satisfied. We
recommend doing that by optimization: find the configuration nearest the
unassembled one at which the constraints are satisfied, and start the
simulation from there. SatisfyMultibodyPlantConstraints()
([C++][c_SatisfyMultibodyPlantConstraints],
[Python][p_SatisfyMultibodyPlantConstraints]) does that. It satisfies the
weld constraints that close kinematic loops, along with the plant's other active
constraints (coupler, distance, ball, weld, and tendon), its joint limits, and
any locked joints. Distance and tendon constraints that are compliant (have
finite stiffness) aren't imposed, so they may still be stretched after assembly.
The Drake examples
`examples/multibody/four_bar/four_bar_unassembled` and
`examples/multibody/strandbeest_unassembled` show how to use it. A system with
loops can usually be assembled in more than one way;
SatisfyMultibodyPlantConstraints() looks for the one nearest the starting
configuration, so start your system near the configuration you intend. If it
fails, it leaves the system in the configuration at which the solver stopped
(when possible). Visualizing that can show you which constraints couldn't be
satisfied; often some of them conflict.

A difficult assembly can be done in stages. In the context, lock some of the
joints (`Joint::Lock()`) or deactivate some of the constraints
(`MultibodyPlant::SetConstraintActiveStatus()`) so that what remains is easier
to satisfy, and assemble that. Then unlock or reactivate some of them and
assemble again from where that stage finished, and repeat until the whole system
is assembled. The constraints you can deactivate include the weld constraints
that close the loops (`MultibodyPlant::GetConstraintIds()` lists them along with
the rest), so a system with several loops can be closed a few loops at a time.
A stage doesn't have to succeed to help: if it fails, it still leaves the system
where the solver stopped, and the next stage starts from there. Locks and active
statuses are part of the context, so they also apply when you simulate from it;
before simulating, unlock any joints and reactivate any constraints that you
locked or deactivated just for assembly.

If you simulate an unassembled system, SAP and CENIC will tend to satisfy the
broken constraints after some initial steps. But those steps are nonphysical
and are likely to involve large forces and high velocities, so you would need
to restart the simulation once the constraints are satisfied, at that
configuration and with the velocities reset to their initial values.

### Disabling automatic loop modeling

If automatic modeling has been disabled, `Finalize()` throws when it finds a
loop. To disable it, call `MultibodyPlant::SetEnableLoopTopology(false)` or
apply a `MultibodyPlantConfig` ([C++][c_MultibodyPlantConfig],
[Python][p_MultibodyPlantConfig]) with `enable_loop_topology` set to `false`
before `Finalize()`. Set the option to `true` to re-enable it. Alternatively,
you can model the loops yourself in one of these ways:

  - Break each loop at a joint and replace the joint by an equivalent constraint
    or by using a `LinearBushingRollPitchYaw`
    ([C++][c_LinearBushingRollPitchYaw],
    [Python][p_LinearBushingRollPitchYaw]) force element.
  - Break each loop by cutting one of the bodies involved in the loop, as the
    automatic modeling does. This introduces a new "shadow" body that will
    follow the "primary" body. For best numerical behavior, distribute the mass
    and inertia 1/2 to each of the two bodies. Use a Weld constraint to attach
    the shadow to its primary. This method has the advantage that joints remain
    uniformly treated and the joint coordinates are unchanged.

It is also possible to introduce loops by accident. Because loops are modeled
automatically, an accidental loop doesn't make `Finalize()` throw. Instead it
adds a shadow body and a weld constraint for each loop, and
`MultibodyPlant::num_loop_constraints()` counts the weld constraints it added
that way. If you didn't intend a loop, check your system description to see
whether some joint may have been connected to the wrong body.

# System Framework

## Context-System mismatch {#framework-context-system-mismatch}

The error message will include one of the following:

  - `A function call on a FooSystem system named '::_::foo' was passed the root
     Diagram's Context instead of the appropriate subsystem context.`
  - `A function call on the root Diagram was passed a subcontext associated with
     its subsystem named '::_::foo' instead of the root context.`
  - `A function call on a BarSystem named '::_::bar' was passed the Context of
     a system named '::_::foo' instead of the appropriate subsystem Context.`

<!-- TODO(SeanCurtis-TRI): This overview of Systems and Contexts would be
 better in a doxygen module and just referenced here. Ping Russ to see if his
 textbook covers this material and if we can/should steal it. -->

<h4>Contexts and Systems: An Overview</h4>

For every `System` ([C++][c_System], [Python][p_System]) there is a
corresponding `Context` ([C++][c_Context], [Python][p_Context]). The `System`
and `Context` work together. The `Context` holds the data values and the
`System` defines the operations on that data.

For example, a `MultibodyPlant` ([C++][c_MultibodyPlant],
[Python][p_MultibodyPlant]) is such a system. We can use an instance of a
`MultibodyPlant` to create one or more `Context`s. Each `Context` contains the
continuous and discrete state values for the plant's model. These `Context`s
can be configured to represent the model in different configurations. However,
if we want to evaluate some mechanical property (e.g., composite inertia of a
robotic arm), we invoke a method on the plant, passing one of the contexts.

We can combine multiple `System`s into a `Diagram` ([C++][c_Diagram],
[Python][p_Diagram]). The `System`s within a `Diagram` will typically have their
ports connected -- this is how the `System`s work together.

`Context`s similarly form a parallel hierarchical structure. The `Context`
associated with a `Diagram` is the combination of all of the `Context`s
associated with the `System`s inside that `Diagram`. The port connections
between `System`s in the `Diagram` are mirrored in the `Diagram`'s `Context`.

<h4>Why did I get this error and how do I get rid of it?</h4>

Many `System` APIs require a `Context`. It is important to pass the *right*
`Context` into the API. What's the difference between a "right" and "wrong"
`Context`?

  - The right `Context` was allocated by the `System` being evaluated.
  - If the `System` is part of a `Diagram`, then the `Context` provided should
    be a reference pointing inside the `Diagram`s `Context` (see below for how
    to do this).

The most common error is to pass the `Diagram`'s `Context` into a constituent
`System`'s API. We'll illustrate this using a `Diagram` with a `MultibodyPlant`.
The solution is to use either `GetMyContextFromRoot()`
([C++][c_GetMyContextFromRoot], [Python][p_GetMyContextFromRoot]) or
`GetMyMutableContextFromRoot()` ([C++][c_GetMyMutableContextFromRoot], [Python]
[p_GetMyMutableContextFromRoot]) as appropriate to extract a particular
`System`'s `Context` from its `Diagram`'s `Context`.

```py
  builder = DiagramBuilder()
  plant, _ = AddMultibodyPlantSceneGraph(builder=builder, time_step=1e-3)
  ...  # Populate the plant with interesting stuff.
  diagram = builder.Build()
  # Create a Context for diagram.
  root_context = diagram.CreateDefaultContext()

  my_body = plant.GetBodyByName("my_body")
  X_WB = RigidTransform(...)  # Define a pose for the body.
  # Error! plant has been given diagram's context.
  plant.SetFreeBodyPose(context=root_context, body=base, X_WB=X_WB_desired)

  # Get the Context for plant from diagram's context.
  plant_context = plant.GetMyContextFromRoot(root_context=root_context)
  # Successful operation; the provided context belongs to plant.
  plant.SetFreeBodyPose(context=plant_context, body=base, X_WB=X_WB_desired)
```

See the notes on [System Compatibility][m_system_compat] for further discussion.

# PyPI (pip)

## No candidate version for this platform {#pip-no-candidate}

<!-- Even though this is only relevant to past versions of Drake that are no
 longer supported, we'll keep this text around to help users of those older
 versions. -->

When installing Drake from PyPI on older platforms such as Ubuntu Focal, you may
receive the error "no candidate version for this platform". This is caused by
older versions of `pip` which do not recognize the `manylinux` platform used by
Drake. This is remedied by installing a newer version of `pip`.

Use of a Python virtual environment may be required in order to get a newer
version of `pip`, e.g.:

```bash
python3 -m venv env
env/bin/pip install --upgrade pip
env/bin/pip install drake
source env/bin/activate
```

# Image rendering

## GL and/or DISPLAY {#gl-init}

When performing image rendering (i.e., camera simulation), sometimes you may
need to configure your computer to provide Drake sufficient access to core
graphics libraries.

Drake renders images using the
[RenderEngine](https://drake.mit.edu/doxygen_cxx/classdrake_1_1geometry_1_1render_1_1_render_engine.html)
abstract base class, which is typically configured using the
[CameraConfig](https://drake.mit.edu/doxygen_cxx/structdrake_1_1systems_1_1sensors_1_1_camera_config.html)
data structure via YAML, which can specify a concrete `RenderEngine` subclass to
be used. Refer to the
[hardware_sim](https://github.com/RobotLocomotion/drake/tree/master/examples/hardware_sim)
example for details.

On Linux, if you are using `RenderEngineVtk` under the default setting
`backend = "EGL"`, then `libEGL.so.1` must be installed. This will typically
already exist on full desktop installs, but might be missing from cloud images.
To install on Ubuntu run `sudo apt-get install libegl1`. To install on Amazon
Linux run `sudo dnf install libglvnd-egl`.

On Linux, if you are using either (1) `RenderEngineVtk` under the non-default
setting `backend = "GLX"`, or (2) `RenderEngineGl`, then you must ensure that
the `$DISPLAY` environment variable is set to an available X11 display server
(e.g., `":1"`) prior to using Drake. If you are running as a desktop user (not
over ssh), then `$DISPLAY` will probably already be set correctly.

For remote rendering (e.g., in the cloud), we recommend avoiding needing any
`$DISPLAY` by using only `RenderEngineVtk` and only with its default `backend`
instead of `GLX`.  If you do need a `GLX` display in the cloud, you'll need to
run a program such as `PyVirtualDisplay`, `Xvfb`, or a full `Xorg` server to
provide it.

# Build problems

## Out of memory {#build-oom}

When compiling Drake from source, the build might run out of memory. The error
message will include the message, "cc: fatal error: Killed signal terminated
program cc1plus".

By default, the Drake build will try use all available CPU and RAM resources on
the machine. Sometimes, when there is not enough RAM per CPU, the build might
crash because it tried to run a compiler process on every vCPU and together
those compilation jobs consumed more RAM than was available.

In this case, you'll need to add a bazel configuration dotfile to your home
directory. Create a text file at `$HOME/.bazelrc` with this content:

```
build --jobs=HOST_CPUS*0.4
```

This instructs the build system to use only 40% of the available vCPUs. You may
tune the fraction up or down to balance build speed vs resource crashes. You may
also specify an exact number like `build --jobs=2` instead of a fraction.

The dotfile will affect any Bazel builds that you run. If you prefer to change
only the Drake build instead of all Bazel builds, you may place the dotfile in
the Drake source tree at `drake/user.bazelrc` instead of your home directory.

Note that the concurrency level passed to `make` (e.g., `make -j 2`) does not
propagate through to affect the concurrency of most of Drake's build steps; you
need to configure the dotfile in order to control the build concurrency.

# Pydrake out of memory {#pydrake-oom}

Pydrake programs often control C++ objects that use a lot of memory, so that
the default behaviors for running garbage collection don't effectively control
memory growth.

The standard Python [gc](https://docs.python.org/3/library/gc.html) module
offers ways to customize the garbage collector's behavior. The easiest way is
to explicitly call ``gc.collect()`` at intervals in your program. This will
perform a full garbage collection. A more sophisticated method is to use
``gc.set_threshold()`` to set custom object count thresholds for your program,
and thus cause automatic collections to run more often.

See also: [Memory management with the Python Bindings](/python_bindings.html#memory-management-with-the-python-bindings)

# Network Configuration

## LCM on macOS {#lcm-macos}

When building and testing Drake from source on macOS, you may
encounter issues with [LCM](https://lcm-proj.github.io/lcm/index.html).
In particular, an error message that can arise is: "LCM self test failed!!
Check your routing tables and firewall settings." LCM relies on
[UDP Multicast](https://lcm-proj.github.io/lcm/content/multicast-setup.html)
over loopback, so multicast traffic must be enabled over the loopback
interface on your computer in order for it to work.

Sometimes this is not explicitly enabled on macOS. If you see this error,
check the routing table by running `netstat -nr`. The following entry in the
IPv4 table is correct:

```
Internet:
Destination        Gateway            Flags               Netif Expire
...
224.0.0/4          lo0                UmS                   lo0
```

If you see a different interface for this address, such as `en0`, then
run the following to change it to loopback (`lo0`):

```
sudo route -nv delete 224.0.0.0/4
sudo route -nv add -net 224.0.0.0/4 -interface lo0
```

<!-- Links to the various Drake doxygen pages.
     Order determined by directory structure first and names second.
-->

<!-- modules -->
[m_system_compat]: https://drake.mit.edu/doxygen_cxx/group__system__compatibility.html

<!-- drake/geometry -->
[c_QueryObject]: https://drake.mit.edu/doxygen_cxx/classdrake_1_1geometry_1_1_query_object.html
[p_QueryObject]: https://drake.mit.edu/pydrake/pydrake.geometry.html#pydrake.geometry.QueryObject_
[c_SceneGraph]: https://drake.mit.edu/doxygen_cxx/classdrake_1_1geometry_1_1_scene_graph.html
[p_SceneGraph]: https://drake.mit.edu/pydrake/pydrake.geometry.html#pydrake.geometry.SceneGraph_

<!-- drake/multibody/inverse_kinematics -->
[c_SatisfyMultibodyPlantConstraints]: https://drake.mit.edu/doxygen_cxx/satisfy__multibody__plant__constraints_8h.html
[p_SatisfyMultibodyPlantConstraints]: https://drake.mit.edu/pydrake/pydrake.multibody.inverse_kinematics.html#pydrake.multibody.inverse_kinematics.SatisfyMultibodyPlantConstraints

<!-- drake/multibody/plant -->
[c_AddMultibodyPlantSceneGraph]: https://drake.mit.edu/doxygen_cxx/classdrake_1_1multibody_1_1_multibody_plant.html#aac66563a5f3eb9e2041bd4fa8d438827
[p_AddMultibodyPlantSceneGraph]: https://drake.mit.edu/pydrake/pydrake.multibody.plant.html#pydrake.multibody.plant.AddMultibodyPlantSceneGraph
[c_LinearBushingRollPitchYaw]: https://drake.mit.edu/doxygen_cxx/classdrake_1_1multibody_1_1_linear_bushing_roll_pitch_yaw.html
[p_LinearBushingRollPitchYaw]: https://drake.mit.edu/pydrake/pydrake.multibody.tree.html#pydrake.multibody.tree.LinearBushingRollPitchYaw
[c_MultibodyPlant]: https://drake.mit.edu/doxygen_cxx/classdrake_1_1multibody_1_1_multibody_plant.html
[p_MultibodyPlant]: https://drake.mit.edu/pydrake/pydrake.multibody.plant.html#pydrake.multibody.plant.MultibodyPlant
[c_MultibodyPlantConfig]: https://drake.mit.edu/doxygen_cxx/structdrake_1_1multibody_1_1_multibody_plant_config.html
[p_MultibodyPlantConfig]: https://drake.mit.edu/pydrake/pydrake.multibody.plant.html#pydrake.multibody.plant.MultibodyPlantConfig

<!-- drake/systems/framework -->
[c_Context]: https://drake.mit.edu/doxygen_cxx/classdrake_1_1systems_1_1_context.html
[p_Context]: https://drake.mit.edu/pydrake/pydrake.systems.framework.html#pydrake.systems.framework.Context
[c_Diagram]: https://drake.mit.edu/doxygen_cxx/classdrake_1_1systems_1_1_diagram.html
[p_Diagram]: https://drake.mit.edu/pydrake/pydrake.systems.framework.html#pydrake.systems.framework.Diagram
[c_GetMyContextFromRoot]: https://drake.mit.edu/doxygen_cxx/classdrake_1_1systems_1_1_system.html#ae7fa91d2b2102457ced3361207724e52
[p_GetMyContextFromRoot]: https://drake.mit.edu/pydrake/pydrake.systems.framework.html#pydrake.systems.framework.System_.System_[float].GetMyMutableContextFromRoot
[c_GetMyMutableContextFromRoot]: https://drake.mit.edu/doxygen_cxx/classdrake_1_1systems_1_1_system.html#ae7fa91d2b2102457ced3361207724e52
[p_GetMyMutableContextFromRoot]: https://drake.mit.edu/pydrake/pydrake.systems.framework.html#pydrake.systems.framework.System_.System_[float].GetMyMutableContextFromRoot
[c_System]: https://drake.mit.edu/doxygen_cxx/classdrake_1_1systems_1_1_system.html
[p_System]: https://drake.mit.edu/pydrake/pydrake.systems.framework.html#pydrake.systems.framework.System
