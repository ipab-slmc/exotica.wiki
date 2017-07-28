This part of the tutorial assumes that EXOTica is already initialised with a problem and solver fully set up and the problem sent to the solver. 

From here we can begin to use EXOTica to solve problems and produce motion plans. We will continue to use the exotica example found in `manual.cpp` as a reference, starting after initialisation is complete:

```C++
    ...

    // Continued from initialisation
    // Create the initial configuration
    Eigen::VectorXd q = Eigen::VectorXd::Zero(any_problem->getScene()->getNumJoints());
    Eigen::MatrixXd solution;


    ROS_INFO_STREAM("Calling solve() in an infinite loop");

    double t = 0.0;
    ros::Rate loop_rate(500.0);
    ros::WallTime init_time = ros::WallTime::now();

    while (ros::ok())
    {
        ros::WallTime start_time = ros::WallTime::now();

        // Update the goal if necessary
        // e.g. figure eight
        t = ros::Duration((ros::WallTime::now() - init_time).toSec()).toSec();
        my_problem->y << 0.6,
                        -0.1 + sin(t * 2.0 * M_PI * 0.5) * 0.1,
                         0.5 + sin(t * M_PI * 0.5) * 0.2;

        // Solve the problem using the IK solver
        any_solver->Solve(q, solution);

        double time = ros::Duration((ros::WallTime::now() - start_time).toSec()).toSec();
        ROS_INFO_STREAM_THROTTLE(0.5, "Finished solving in "<<time<<"s. Solution ["<<solution<<"]");
        q = solution.row(solution.rows() - 1);

        my_problem->Update(q);
        my_problem->getScene()->getSolver().publishFrames();

        ros::spinOnce();
        loop_rate.sleep();
    }

    // All classes will be destroyed at this point.
}
...
```

## Code Explained 

Firstly, we must set up a vector of initial joint variables to be fed into the solver. Here we initialise the joints to zero angles: 
```C++
    Eigen::VectorXd q = Eigen::VectorXd::Zero(any_problem->getScene()->getNumJoints());
```
Here we use the kinematic description of the robot to determine the size of the vector (`any_problem->getScene()->getNumJoints()`). This vector can naturally be changed to whatever joint configuration is required for your motion planning purposes. for example, after instantiating `q`:
```C++
q << joint_start[0],joint_start[1],joint_start[2],joint_start[3],joint_start[4],joint_start[5],joint_start[6];
```
and so on. This init joint configuration vector will be sent to the solver later. 

When we do call the solver, we will get the motion plan back as an n*DOF matrix, where n is the number of steps along the trajectory. A dynamic matrix container will need to be created to hold this. This is created in the next line:
```C++
Eigen::MatrixXd solution;
```
Now we have a starting point and something to hold the trajectory, we need somewhere to go. It's time to set the goal.

Methods of goal setting vary according to the problem and your requirements. Two methods exist for the IK_solver. The method used in the tutorial specifies the goal for all IK_solver task maps by setting the `y` value to the desired goal:
```C++
        my_problem->y << 0.6,  // X Position
                        -0.1 + sin(t * 2.0 * M_PI * 0.5) * 0.1, // Y Position
                         0.5 + sin(t * M_PI * 0.5) * 0.2; // Z Position
```
> NOTE: To set the goal for an individual map, use the `setGoal()` function. This requires the name of the task map and a Eigen vector containing the Cartesian coordinates of the goal: 

```C++  Eigen::VectorXd goal(3); 

    goal << 0.6,0.8,0.5;

    my_problem->setGoal("Position",goal);
```
> See more about goal setting in the individual problem pages.

Now the initial joint positions have been set, we have the solution container and have set the goal, we are ready to solve the problem using the `any_solver` container in which we stored the generic solver in earlier and passing the initial joint states `q` and the trajectory holder: 
```C++
    any_solver->Solve(q, solution);
```
