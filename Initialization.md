Initialization of core components is done via Initializers.
An initializer is a collection of properties that each objects uses to initialize itself. These could be either required or optional. Each core class can get the value of these properties from its initializer, e.g. a solver may require number of iterations or a convergence rate.

The initializers may be created manually (c++), from config files (XML) or using wrappers (python). They provide a useful abstractions for creating and initializing EXOTica core components directly from scripts or configuration files.

# Creating a core class
A core class is a class derived from ```MotionSolver```, ```PlanningProblem```, ```TaskDefinition``` or ```TaskMap```. For the class to be valid, it also have to inherit from ```Instantiable<>``` templated class, e.g.:
```c++
class JointLimit: public TaskMap, public Instantiable<JointLimitInitializer>
{
public:
  virtual void Instantiate(JointLimitInitializer& init);
  ...
}
```
In the case above, ```JointLimitInitializer``` is the template parameter and the type used for initialization. You can then use the parameters of ```JointLimitInitializer``` to initialize the ```JointLimit``` class:
```c++
void JointLimit::Instantiate(JointLimitInitializer& init)
{
  double percent = init.SafePercentage;
  ...
}
```
The property ```init.SafePercentage``` is of type ```Property<double>```. You can use properties in the following way:
```c++
// Useful during initialization
double percent = init.SafePercentage; // Get value through type case.
double percent = init.SafePercentage.getValue(); // Get value via accessor (good for resolving type ambiguities).
init.SafePercentage = 0.0; // Set value through assignment overload.
if(init.SafePercentage.isSet) doSomething(); // Check if value has been set.
if(init.SafePercentage.isRequired) doSomething(); // Check if property is necessary for initialization.

// Useful for identifying types and properties
std::string type = init.SafePercentage.getType(); // Get data type name ("double" in this case).
std::string type = init.SafePercentage.getName(); // Get property name ("SafePercentage" in this case).
if(init.SafePercentage.isContainer()) doSomething(); // Check if this property type is a property as well (i.e. contains a property, good for recursion).
if(init.SafePercentage.isContainerVector()) doSomething(); // Check if this property type is a "std::vector<>" of properties.
```

# Creating specialized initializers
Each core class requires some properties to initialize successfully and some properties that are optional. The way to declare properties, their default values and whether are required or optional is to create a specialized initializer type. This can be done by defining it in a initializer file, e.g. ```init/JointLimit.in``` contains:
```
#extends <exotica/TaskMap>
Required double SafePercentage;
```
The file name (excluding the extension ```.in```) defines the name of the type: ```JointLimit.in```>>```exotica::JointLimitInitializer```.
The syntax is as follows:
```
// Comments start with "//" 
#include <Eigen/Dense> // Include c++ headers
#extends <exotica/PlanningProblem> // Extend existing initializers (weak inheritance)
Required double Tolerance; // Create a required property (no default value)
Required Eigen::VectorXd W; // Create a required property with included type
Optional int T = 1; // Create an optional property (default value provided)
```

### Compiling initializers
To compile a package defining new initializers, add the following lines to your CMakeLists.txt:
```cmake
project(MyProjectName)

...

catkin_package(
# ... catkin package stuff

# Add all names of defined initializers
AddInitializer(IKsolver)

# Generate initializers
GenInitializers()

...

# Add initializers dependency to your executable
add_dependencies(MyExecutableName MyProjectName_initializers)
```