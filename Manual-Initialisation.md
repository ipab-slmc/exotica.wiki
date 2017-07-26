Manual initialisation encapsulates all initialisation and handling of EXOTica within your own C++ code, with no external XML files. This could be a preferred if your project has been finalised and does not need to be changed or if you prefer to have all your EXOTica code in one place. 

In this tutorial, we will use the example of manual initialisation for the UnconstrainedEndPoseProblem found in the `exotica_examples` [here](https://github.com/openhumanoids/exotica/blob/master/examples/exotica_examples/src/manual.cpp):
```C++
#include <exotica/Exotica.h>

// Manual initialization requires dependency on specific solvers and task maps:
#include <ik_solver/IKsolverInitializer.h>
#include <task_map/EffPositionInitializer.h>

using namespace exotica;

void run()
{
    // Scene using joint group 'arm'
    SceneInitializer scene("MyScene","arm");

    // End-effector task map with two position frames
    EffPositionInitializer map("Position","MyScene",false,
    {FrameInitializer("lwr_arm_6_link")});

    // Create a task using the map above (goal will be specified later)
    Eigen::VectorXd W(7);
    W << 7,6,5,4,3,2,1;

    UnconstrainedEndPoseProblemInitializer problem("MyProblem",scene,W,false,{map});
    IKsolverInitializer solver("MySolver");
    solver.C = 1e-3;
    solver.MaxIt = 1;
    solver.MaxStep = 0.1;
...
```

## The Code Explained

### Include Initialisers 

At the top of the script, two initialiser header files are included: one for the `ik_solver/IKsolverInitializer.h` and one for `task_map/EffPositionInitializer.h`. 

When initialising manually, the appropriate initialisers must be included for both the task map and the solver. These are stored in the `exotations` directory under `task_maps` and `solvers` respectively.

Currently available solvers are:

```C++
#include <ompl_solver/OMPLsolverInitializer.h>
#include <aico/AICOsolverInitializer.h>
#include <ik_solver/IKsolverInitializer.h>
```
Once we have included the correct initialisers, we must initialise the: 
* `scene` 
* `map` 
* `task`
* `problem` 
* `solver`

### Scene Initialisation 

When initialising the scene, we create an instance of the `SceneInitializer`, which here we assign the name `scene`. 

```C++
    // Scene using joint group 'arm'
    SceneInitializer scene("MyScene","arm");
```

We must also pass in two arguments during initialisation: the name of the scene (to be used later) and the name of the joint group specified in the SRDF file. [Here](https://github.com/openhumanoids/exotica/blob/master/examples/exotica_examples/resources/lwr_simplified.srdf) in the example SRDF we see: 
```XML 
<group name="arm">
```

The name given in this file must match the one that is passed into the scene initialiser. This will direct EXOTica to the dimensions of the arm used for motion planning. 

### Map Initialisation 

Maps are initialised in the same way as scenes. Here we name the `EffPositionInitializer` `map` and a we call the map by the name `"Position"`. 

```C++
    // End-effector task map with a position frame
    EffPositionInitializer map("Position","MyScene",false,
    {FrameInitializer("lwr_arm_6_link")});
```

From here, the map initialiser also requires a `scene`, a debug argument and an end-effector link. 

We provide the `scene` to the map using the name of the scene we created in the previous block. In this tutorial we used the name `"MyScene"`, so this is what we will pass to the `map`.

Next, we'll set the `debug argument`; this can be true or false depending on your preference. 

Finally, we must set the end effector link by wrapping it within a `FrameInitializer`. The name of the end effector that is supplied must be the name of a link within the URDF file. 

When we plug in the name of the end-effector `"lwr_arm_6_link"` from our example URDF file, we have: 

```C++
{FrameInitializer("lwr_arm_6_link")}
```

### Task
### Problem
### Solver

TBF
