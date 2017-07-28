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
Here we use the kinematic description of the robot to determine the size of the vector (`any_problem->getScene()->getNumJoints()`). This vector can naturally be changed to whatever joint configuration is required for your motion planning purposes. 

