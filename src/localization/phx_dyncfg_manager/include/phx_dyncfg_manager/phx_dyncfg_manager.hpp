// Modified from arl_perception_abstraction dyncfg_ros2.h

#pragma once

#include <rclcpp/rclcpp.hpp>

// for dynamic parameter callbacks
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rcl_interfaces/msg/floating_point_range.hpp>
#include <rcl_interfaces/msg/integer_range.hpp>

#include <chrono>
#include <future>
#include <thread>
#include <variant>
#include <algorithm>

class DynamicParameterManagerNode
{
  //wraps ros2 Node to allow for dynamically configurable parameters
  public:
    using CallbackT = std::function<bool(const rclcpp::Parameter & parameter)>;

    DynamicParameterManagerNode(rclcpp::Node::WeakPtr node_ptr)
    {
      node_ptr_ = node_ptr;

      auto shared_node_ptr = node_ptr_.lock();

      //param_callback_handle_ = node_ptr->add_on_set_parameters_callback(std::bind(&DynamicParameterManagerNode::dynamicParametersCallback, this, std::placeholders::_1));
      param_subscriber_ = std::make_shared<rclcpp::ParameterEventHandler>(shared_node_ptr);
      RCLCPP_INFO_STREAM(shared_node_ptr->get_logger(), "Created dynamically reconfigurable node!..." << std::string(shared_node_ptr->get_fully_qualified_name()));
      
      // This is to handle sub node namespacing
      if(shared_node_ptr->get_sub_namespace().empty())
      {
        RCLCPP_INFO_STREAM(shared_node_ptr->get_logger(), "No sub namespace for " << shared_node_ptr->get_fully_qualified_name());
        sub_namespace_ = "";
      } else {
        RCLCPP_INFO_STREAM(shared_node_ptr->get_logger(), "Node " << shared_node_ptr->get_fully_qualified_name() << " has sub namespace " << shared_node_ptr->get_sub_namespace());
        sub_namespace_ = shared_node_ptr->get_sub_namespace() + ".";
        std::replace(sub_namespace_.begin(), sub_namespace_.end(), '/', '.');
      }
    }

    template<typename T>
    void handleParams(const std::string &paramName, const T &paramValue)
    {
      // takes in new param names and creates variables with those names
      // maps the parameter name to the pointer of the created variable for dynamic reconfiguration

      // print initial parameters
      // RCLCPP_INFO_STREAM(node_ptr->get_logger(), "Initial parameters...");

      // printNodeParams();
      setParam(paramName, paramValue);
      //printNodeParams();
    }

    void printNodeParams()
    {
      auto shared_node_ptr = node_ptr_.lock();
      for (const auto& [key, value] : intParams)
      {
        RCLCPP_INFO_STREAM(shared_node_ptr->get_logger(), key << " : " << value << " (pointer) - " << *value << " (value) ");
      }
      for (const auto& [key, value] : strParams)
      {
        RCLCPP_INFO_STREAM(shared_node_ptr->get_logger(), key << " : " << value << "(pointer) - " << *value << " (value) ");
      }
      for (const auto& [key, value] : doubleParams)
      {
        RCLCPP_INFO_STREAM(shared_node_ptr->get_logger(), key << " : " << value << "(pointer) - " << *value << " (value) ");
      }
      for (const auto& [key, value] : boolParams)
      {
        RCLCPP_INFO_STREAM(shared_node_ptr->get_logger(), key << " : " << value << "(pointer) - " << *value << " (value) ");
      }
      for (const auto& [key, value] : strArrayParams)
      {
        RCLCPP_INFO_STREAM(shared_node_ptr->get_logger(), key << " : " << value << "(pointer)");
      }
      for (const auto& [key, value] : intArrayParams)
      {
        RCLCPP_INFO_STREAM(shared_node_ptr->get_logger(), key << " : " << value << "(pointer)");
      }
      for (const auto& [key, value] : doubleArrayParams)
      {
        RCLCPP_INFO_STREAM(shared_node_ptr->get_logger(), key << " : " << value << "(pointer)");
      }
      for (const auto& [key, value] : boolArrayParams)
      {
        RCLCPP_INFO_STREAM(shared_node_ptr->get_logger(), key << " : " << value << "(pointer)");
      }
    }

    rcl_interfaces::msg::SetParametersResult dynamicParametersCallback(const std::vector<rclcpp::Parameter> &parameters)
    {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      result.reason = "success";
      for (const auto &parameter : parameters)
      {
        // determine parameter type and extract parameter value
        if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_STRING)
        {
          std::string value = parameter.as_string();
          handleParams(parameter.get_name(), value);
        }
        else if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_BOOL)
        {
          bool value = parameter.as_bool();
          handleParams(parameter.get_name(), value);
        }
        else if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
        {
          int value = parameter.as_int();
          handleParams(parameter.get_name(), value);
        }
        else if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
        {
          double value = parameter.as_double();
          handleParams(parameter.get_name(), value);
        }
        else if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_STRING_ARRAY)
        {
          std::vector<std::string> value = parameter.as_string_array();
          handleParams(parameter.get_name(), value);
        }
        else if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_BOOL_ARRAY)
        {
          std::vector<bool> value = parameter.as_bool_array();
          handleParams(parameter.get_name(), value);
        }
        else if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY)
        {
          std::vector<int64_t> value = parameter.as_integer_array();
          handleParams(parameter.get_name(), value);
        }
        else if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY)
        {
          std::vector<double> value = parameter.as_double_array();
          handleParams(parameter.get_name(), value);
        }
      }
      return result;
    }

    void dynamicParameterCallback(const rclcpp::Parameter & parameter, CallbackT callback)
    {
      // determine parameter type and extract parameter value
      if (callback(parameter))
      {
        //stuff
      }
      else if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_STRING)
      {
        std::string value = parameter.as_string();
        handleParams(parameter.get_name(), value);
      }
      else if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_BOOL)
      {
        bool value = parameter.as_bool();
        handleParams(parameter.get_name(), value);
      }
      else if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
      {
        int value = parameter.as_int();
        handleParams(parameter.get_name(), value);
      }
      else if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
      {
        double value = parameter.as_double();
        handleParams(parameter.get_name(), value);
      }
      else if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_STRING_ARRAY)
      {
        std::vector<std::string> value = parameter.as_string_array();
        handleParams(parameter.get_name(), value);
      }
      else if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_BOOL_ARRAY)
      {
        std::vector<bool> value = parameter.as_bool_array();
        handleParams(parameter.get_name(), value);
      }
      else if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY)
      {
        std::vector<int64_t> value = parameter.as_integer_array();
        handleParams(parameter.get_name(), value);
      }
      else if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY)
      {
        std::vector<double> value = parameter.as_double_array();
        handleParams(parameter.get_name(), value);
      }

      return;
    }

    template<typename X, typename T>
    auto declareParam(const std::string& paramName, X& refVar, T&& defaultValue)
    {
      return declareParam_(sub_namespace_ + paramName, refVar, defaultValue);//, std::nullopt);//, std::nullopt, std::nullopt);
    }

    template<typename X, typename T>
    auto declareParam(const std::string& paramName, X& refVar, T&& defaultValue, 
                      std::string description) {
      std::optional<std::string> description_ = description;
      return declareParam_(sub_namespace_ + paramName, refVar, defaultValue, description_);//, std::nullopt, std::nullopt);
    }

    template<typename X, typename T>
    auto declareParam(const std::string& paramName, X& refVar, T&& defaultValue, 
                      std::string description, CallbackT callback) {
      std::optional<std::string> description_ = description;
      return declareParam_(sub_namespace_ + paramName, refVar, defaultValue, description_, callback);//, std::nullopt, std::nullopt);
    }


    /*template<typename X, typename T>
    auto declareParam(const std::string& paramName, X& refVar, T&& defaultValue, 
                      T lower_bound, T upper_bound) {
      std::optional<T> lower_bound_, upper_bound_;
      lower_bound_ = lower_bound;
      upper_bound_ = upper_bound;
      return declareParam(paramName, refVar, defaultValue, std::nullopt, lower_bound_, upper_bound_);
    }*/

    template<typename X, typename T>
    auto declareParam(const std::string& paramName, X& refVar, T&& defaultValue, 
                      std::string description, T&& lower_bound, T&& upper_bound, CallbackT callback = [](const rclcpp::Parameter& parameter){return false;}) {
      std::optional<std::string> description_ = description;
      if constexpr (std::is_same_v<std::decay_t<T>, int>) {
        std::optional<int> lower_bound_, upper_bound_;
        lower_bound_ = lower_bound;
        upper_bound_ = upper_bound;
        return declareParam_int(sub_namespace_ + paramName, refVar, defaultValue, description_, lower_bound_, upper_bound_, callback);
      } else if constexpr (std::is_same_v<std::decay_t<T>, double>) {
        std::optional<double> lower_bound_, upper_bound_;
        lower_bound_ = lower_bound;
        upper_bound_ = upper_bound;
        return declareParam_double(sub_namespace_ + paramName, refVar, defaultValue, description_, lower_bound_, upper_bound_, callback);
      } else {
        return;
      }
    }

    template<typename X, typename T>
    auto declareParam_int(const std::string& paramName, X& refVar, T&& defaultValue, 
                      std::optional<std::string>& description = std::nullopt, 
                      std::optional<int> lower_bound = std::nullopt,
                      std::optional<int> upper_bound = std::nullopt,
                      CallbackT callback = [](const rclcpp::Parameter& parameter){return false;}) {
      // create the pointers to memory for each parameter that you add so that you can
      // dynamically change them from the command line
      auto shared_node_ptr = node_ptr_.lock();
      if (!shared_node_ptr->has_parameter(paramName))
      {
        rcl_interfaces::msg::ParameterDescriptor descript;
        descript.name = paramName;
        if (description)
          descript.description = *description;
        if constexpr (std::is_same_v<std::decay_t<T>, int>) {
          descript.type = rclcpp::PARAMETER_INTEGER;
          rcl_interfaces::msg::IntegerRange range;
          if (lower_bound)
            range.from_value = *lower_bound;
          if (upper_bound)
            range.to_value = *upper_bound;
          descript.integer_range.push_back(range);
        } else {
          RCLCPP_WARN_STREAM(shared_node_ptr->get_logger(), "Unsupported parameter type for parameter " << paramName);
          return;
        }

        shared_node_ptr->declare_parameter(paramName, defaultValue, descript);
        auto tmp_handle = param_subscriber_->add_parameter_callback(paramName, [this, cb = callback](const rclcpp::Parameter& parameter){dynamicParameterCallback(parameter, cb);});
        param_cbs_.push_back(tmp_handle);
      }

      // RCLCPP_INFO_STREAM(node_ptr->get_logger(), paramName << " -> " << &refVar);

      if constexpr (std::is_same_v<std::decay_t<T>, int>) {
        // RCLCPP_INFO_STREAM(node_ptr->get_logger(), "Set current parameter of type [int]...");
        if (this->intParams.find(paramName) == this->intParams.end())
          this->intParams[paramName] = &refVar;
        *this->intParams[paramName] = shared_node_ptr->get_parameter(paramName).as_int();
        return this->intParams[paramName];
      } else {
        // RCLCPP_ERROR_STREAM(node_ptr->get_logger(), "Error: Cannot add parameter. Datatype " << boost::typeindex::type_id<T>().pretty_name() << " not supported.");
      }
    }

    template<typename X, typename T>
    auto declareParam_double(const std::string& paramName, X& refVar, T&& defaultValue, 
                      std::optional<std::string>& description = std::nullopt, 
                      std::optional<double> lower_bound = std::nullopt,
                      std::optional<double> upper_bound = std::nullopt,
                      CallbackT callback = [](const rclcpp::Parameter& parameter){return false;}) {
      // create the pointers to memory for each parameter that you add so that you can
      // dynamically change them from the command line
      auto shared_node_ptr = node_ptr_.lock();
      if (!shared_node_ptr->has_parameter(paramName))
      {
        rcl_interfaces::msg::ParameterDescriptor descript;
        descript.name = paramName;
        if (description)
          descript.description = *description;
        if constexpr (std::is_same_v<std::decay_t<T>, double>) {
          descript.type = rclcpp::PARAMETER_DOUBLE;
          rcl_interfaces::msg::FloatingPointRange range;
          if (lower_bound)
            range.from_value = *lower_bound;
          if (upper_bound)
            range.to_value = *upper_bound;
          descript.floating_point_range.push_back(range);
        } else {
          RCLCPP_WARN_STREAM(shared_node_ptr->get_logger(), "Unsupported parameter type for parameter " << paramName);
          return;
        }

        shared_node_ptr->declare_parameter(paramName, defaultValue, descript);
        auto tmp_handle = param_subscriber_->add_parameter_callback(paramName, [this, cb = callback](const rclcpp::Parameter& parameter){dynamicParameterCallback(parameter, cb);});//std::bind(&DynamicParameterManagerNode::dynamicParameterCallback, this, std::placeholders::_1));
        param_cbs_.push_back(tmp_handle);
      }

      // RCLCPP_INFO_STREAM(node_ptr->get_logger(), paramName << " -> " << &refVar);

      if constexpr (std::is_same_v<std::decay_t<T>, double>) {
        // RCLCPP_INFO_STREAM(node_ptr->get_logger(), "Set current parameter of type [int]...");
        if (this->doubleParams.find(paramName) == this->doubleParams.end())
          this->doubleParams[paramName] = &refVar;
        *this->doubleParams[paramName] = shared_node_ptr->get_parameter(paramName).as_double();
        return this->doubleParams[paramName];
      } else {
        // RCLCPP_ERROR_STREAM(node_ptr->get_logger(), "Error: Cannot add parameter. Datatype " << boost::typeindex::type_id<T>().pretty_name() << " not supported.");
      }
    }


    template<typename X, typename T>
    auto declareParam_(const std::string& paramName, X& refVar, T&& defaultValue, 
                      std::optional<std::string> description = std::nullopt, CallbackT callback = [](const rclcpp::Parameter& parameter){return false;}) {//, 
                      //std::optional<T> lower_bound = std::nullopt, 
                      //std::optional<T> upper_bound = std::nullopt) {
      // create the pointers to memory for each parameter that you add so that you can
      // dynamically change them from the command line

      auto shared_node_ptr = node_ptr_.lock();

      if (!shared_node_ptr->has_parameter(paramName))
      {
        rcl_interfaces::msg::ParameterDescriptor descript;
        descript.name = paramName;
        if (description)
          descript.description = *description;
        if constexpr (std::is_same_v<std::decay_t<T>, bool>) {
          descript.type = rclcpp::PARAMETER_BOOL;
        } else if constexpr (std::is_same_v<std::decay_t<T>, int>) {
          descript.type = rclcpp::PARAMETER_INTEGER;
        } else if constexpr (std::is_same_v<std::decay_t<T>, double>) {
          descript.type = rclcpp::PARAMETER_DOUBLE;
          rcl_interfaces::msg::FloatingPointRange range;
        } else if constexpr (std::is_same_v<std::decay_t<T>, std::string>) {
          descript.type = rclcpp::PARAMETER_STRING;
        } else if constexpr (std::is_same_v<std::decay_t<T>, std::vector<bool>>) {
          descript.type = rclcpp::PARAMETER_BOOL_ARRAY;
        } else if constexpr (std::is_same_v<std::decay_t<T>, std::vector<int>>) {
          descript.type = rclcpp::PARAMETER_INTEGER_ARRAY;
        } else if constexpr (std::is_same_v<std::decay_t<T>, std::vector<double>>) {
          descript.type = rclcpp::PARAMETER_DOUBLE_ARRAY;
        } else if constexpr (std::is_same_v<std::decay_t<T>, std::vector<std::string>>) {
          descript.type = rclcpp::PARAMETER_STRING_ARRAY;
        } else {
          RCLCPP_WARN_STREAM(shared_node_ptr->get_logger(), "Unsupported parameter type for parameter " << paramName);
          //return;
        }

        shared_node_ptr->declare_parameter(paramName, defaultValue, descript);
        auto tmp_handle = param_subscriber_->add_parameter_callback(paramName, [this, cb = callback](const rclcpp::Parameter& parameter){dynamicParameterCallback(parameter, cb);});
        param_cbs_.push_back(tmp_handle);
      }

      // RCLCPP_INFO_STREAM(node_ptr->get_logger(), paramName << " -> " << &refVar);

      if constexpr (std::is_same_v<std::decay_t<T>, int>) {
        // RCLCPP_INFO_STREAM(node_ptr->get_logger(), "Set current parameter of type [int]...");
        if (this->intParams.find(paramName) == this->intParams.end())
          this->intParams[paramName] = &refVar;
        *this->intParams[paramName] = shared_node_ptr->get_parameter(paramName).as_int();
        return this->intParams[paramName];
      } else if constexpr (std::is_same_v<std::decay_t<T>, std::string>) {
        // RCLCPP_INFO_STREAM(node_ptr->get_logger(), "Set current parameter of type [std::string]...");
        if (this->strParams.find(paramName) == this->strParams.end())
          this->strParams[paramName] = &refVar;
        *this->strParams[paramName] = shared_node_ptr->get_parameter(paramName).as_string();
        return this->strParams[paramName];
      } else if constexpr (std::is_same_v<std::decay_t<T>, double>) {
        // RCLCPP_INFO_STREAM(node_ptr->get_logger(), "Set current parameter of type [double]...");
        if (this->doubleParams.find(paramName) == this->doubleParams.end())
          this->doubleParams[paramName] = &refVar;
        *this->doubleParams[paramName] = shared_node_ptr->get_parameter(paramName).as_double();
        return this->doubleParams[paramName];
      } else if constexpr (std::is_same_v<std::decay_t<T>, bool>) {
        // RCLCPP_INFO_STREAM(node_ptr->get_logger(), "Set current parameter of type [bool]...");
        if (this->boolParams.find(paramName) == this->boolParams.end())
          this->boolParams[paramName] = &refVar;
        *this->boolParams[paramName] = shared_node_ptr->get_parameter(paramName).as_bool();
        return this->boolParams[paramName];
      } else if constexpr (std::is_same_v<std::decay_t<T>, std::vector<std::string>>) {
        // RCLCPP_INFO_STREAM(node_ptr->get_logger(), "Set current parameter of type [std::vector<std::string>]...");
        if (this->strArrayParams.find(paramName) == this->strArrayParams.end())
          this->strArrayParams[paramName] = &refVar;
        *this->strArrayParams[paramName] = shared_node_ptr->get_parameter(paramName).as_string_array();
        return this->strArrayParams[paramName];
      } else if constexpr ((std::is_same_v<std::decay_t<T>, const char*> || std::is_convertible_v<T, const char*>) && !std::is_same_v<std::decay_t<T>, std::vector<std::string>>) {
        // RCLCPP_INFO_STREAM(node_ptr->get_logger(), "Set current parameter of type [const char*]...");
        if (this->strParams.find(paramName) == this->strParams.end())
          this->strParams[paramName] = &refVar; // Convert const char* to std::string
        *this->strParams[paramName] = shared_node_ptr->get_parameter(paramName).as_string(); // Convert const char* to std::string
        return this->strParams[paramName];
      } else if constexpr (std::is_same_v<std::decay_t<T>, std::vector<int>>) {
        if (this->intArrayParams.find(paramName) == this->intArrayParams.end())
          this->intArrayParams[paramName] = &refVar;
        *this->intArrayParams[paramName] = shared_node_ptr->get_parameter(paramName).as_integer_array();
        return this->intArrayParams[paramName];
      } else if constexpr (std::is_same_v<std::decay_t<T>, std::vector<double>>) {
        if (this->doubleArrayParams.find(paramName) == this->doubleArrayParams.end())
          this->doubleArrayParams[paramName] = &refVar;
        *this->doubleArrayParams[paramName] = shared_node_ptr->get_parameter(paramName).as_double_array();
        return this->doubleArrayParams[paramName];        
      } else if constexpr (std::is_same_v<std::decay_t<T>, std::vector<bool>>) {
        if (this->boolArrayParams.find(paramName) == this->boolArrayParams.end())
          this->boolArrayParams[paramName] = &refVar;
        *this->boolArrayParams[paramName] = shared_node_ptr->get_parameter(paramName).as_bool_array();
        return this->boolArrayParams[paramName];
      } else {
        // RCLCPP_ERROR_STREAM(node_ptr->get_logger(), "Error: Cannot add parameter. Datatype " << boost::typeindex::type_id<T>().pretty_name() << " not supported.");
      }
    }

    template<typename T>
    auto declare_parameter(const std::string& paramName, T&& paramValue, CallbackT callback = [](const rclcpp::Parameter& parameter){return false;}) {
      // create the pointers to memory for each parameter that you add so that you can
      // dynamically change them from the command line
      auto shared_node_ptr = node_ptr_.lock();
      shared_node_ptr->declare_parameter(paramName, paramValue);
      auto tmp_handle = param_subscriber_->add_parameter_callback(paramName, [this, cb = callback](const rclcpp::Parameter& parameter){dynamicParameterCallback(parameter, cb);});
      param_cbs_.push_back(tmp_handle);
    }

    template<typename T>
    void setParam(const std::string& paramName, T&& paramValue) {
      // RCLCPP_INFO_STREAM(rclcpp::get_logger("Calling set dynamic config ros2 parameters..."), "");
      // create the pointers to memory for each parameter that you add so that you can
      // dynamically change them from the command line
      if constexpr (std::is_same_v<std::decay_t<T>, int>) {
        // the below return occurs if the key does not yet exist. this occurs if the setDyncfgRos2Param is
        // called before the parameter is actually declared, which does occur every time a new variable is
        // declared due to the callbacks being called if a parameter is declared. this should be addressed
        // in the future as it is a bit inefficient.
        if (this->intParams.find(paramName) == this->intParams.end())
          return;
        *this->intParams[paramName] = std::forward<T>(paramValue);
        //RCLCPP_INFO_STREAM(node_ptr->get_logger(), "Set current parameter of type [int]...");
      } else if constexpr (std::is_same_v<std::decay_t<T>, std::string>) {
        if (this->strParams.find(paramName) == this->strParams.end())
          return;
        *this->strParams[paramName] = std::forward<T>(paramValue);
        //RCLCPP_INFO_STREAM(node_ptr->get_logger(), "Set current parameter of type [std::string]...");
      } else if constexpr (std::is_same_v<std::decay_t<T>, double>) {
        if (this->doubleParams.find(paramName) == this->doubleParams.end())
          return;
        *this->doubleParams[paramName] = std::forward<T>(paramValue);
        //RCLCPP_INFO_STREAM(node_ptr->get_logger(), "Set current parameter of type [double]...");
      } else if constexpr (std::is_same_v<std::decay_t<T>, bool>) {
        if (this->boolParams.find(paramName) == this->boolParams.end())
          return;
        *this->boolParams[paramName] = std::forward<T>(paramValue);
        //RCLCPP_INFO_STREAM(node_ptr->get_logger(), "Set current parameter of type [bool]...");
      } else if constexpr (std::is_same_v<std::decay_t<T>, std::vector<std::string>>) {
        if (this->strArrayParams.find(paramName) == this->strArrayParams.end())
          return;
        *this->strArrayParams[paramName] = std::forward<T>(paramValue);
        //RCLCPP_INFO_STREAM(node_ptr->get_logger(), "Set current parameter of type [std::vector<std::string>]...");
      } else if constexpr ((std::is_same_v<std::decay_t<T>, const char*> || std::is_convertible_v<T, const char*>) && !std::is_same_v<std::decay_t<T>, std::vector<std::string>>) {
        if (this->strParams.find(paramName) == this->strParams.end())
          return;
        *this->strParams[paramName] = std::string(paramValue); // Convert const char* to std::string
        //RCLCPP_INFO_STREAM(node_ptr->get_logger(), "Set current parameter of type [const char*]...");
      } else if constexpr (std::is_same_v<std::decay_t<T>, std::vector<int>>) {
        if (this->intArrayParams.find(paramName) == this->intArrayParams.end())
          return;
        *this->intArrayParams[paramName] = std::forward<T>(paramValue);
      } else if constexpr (std::is_same_v<std::decay_t<T>, std::vector<double>>) {
        if (this->doubleArrayParams.find(paramName) == this->doubleArrayParams.end())
          return;
        *this->doubleArrayParams[paramName] = std::forward<T>(paramValue);      
      } else if constexpr (std::is_same_v<std::decay_t<T>, std::vector<bool>>) {
        if (this->boolArrayParams.find(paramName) == this->boolArrayParams.end())
          return;
        *this->boolArrayParams[paramName] = std::forward<T>(paramValue);
      } else {
        //RCLCPP_ERROR_STREAM(node_ptr->get_logger(), "Error: Cannot add parameter. Datatype " << boost::typeindex::type_id<T>().pretty_name() << " not supported.");
      }
    }

  private:
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;
    std::shared_ptr<rclcpp::ParameterEventHandler> param_subscriber_;
    std::vector<rclcpp::ParameterCallbackHandle::SharedPtr> param_cbs_;
    rclcpp::Node::WeakPtr node_ptr_;
    std::string sub_namespace_;
    std::unordered_map<std::string, bool*> boolParams;
    std::unordered_map<std::string, int*> intParams;
    std::unordered_map<std::string, double*> doubleParams;
    std::unordered_map<std::string, std::string*> strParams;
    std::unordered_map<std::string, std::vector<bool>*> boolArrayParams;
    std::unordered_map<std::string, std::vector<int>*> intArrayParams;
    std::unordered_map<std::string, std::vector<double>*> doubleArrayParams;
    std::unordered_map<std::string, std::vector<std::string>*> strArrayParams;
};