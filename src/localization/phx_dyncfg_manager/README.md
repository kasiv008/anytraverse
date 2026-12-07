# phx_dyncfg_manager

This package provides an easy to use library for managing dynamic parameters in ROS2. Rather than requiring multiple lines to define a parameter properly, this library allows you to define it in one and will handle all the additional set up.

To use the `phx_dyncfg_manager` first set up the manager like so 

```
std::shared_ptr<DynamicParameterManagerNode> dyncfg_node_ptr_ = std::make_shared<DynamicParameterManagerNode>([NODE POINTER]);
``` 
Once the manager is set up dynamic parameters can easily be defined with the `declareParam` function. For example, 

```
dyncfg_node_ptr_->declareParam(std::string("mppi.time_horizon"), mppi_params.time_horizon, 10.0, std::string("The horizon of planning in seconds(including delays)."), 1.0, 10.0);
```

The full function declaration is as follows:

```
declareParam(Parameter name, Parameter variable, Parameter default value, [Optional] Parameter description, [Optional] Parameter minimim value, [Optional] Parameter maximum value, [Optional] Custom parameter callback)
```

The only required arguments are the `Parameter name`, `Parameter variable`, and the `Parameter default value`. 

If no `Custom parameter callback` is provided, the default callback will place any received updates directly into the provided `Parameter variable`.