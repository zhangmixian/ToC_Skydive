#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};




// Corresponds to discover__srv__HmsFaultLookup_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct HmsFaultLookup_Request {
    /// 完整故障码（0xDDDDMMMMIIFFLL，含等级）
    pub codes: Vec<u64>,

}



impl Default for HmsFaultLookup_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::HmsFaultLookup_Request::default())
  }
}

impl rosidl_runtime_rs::Message for HmsFaultLookup_Request {
  type RmwMsg = super::srv::rmw::HmsFaultLookup_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        codes: msg.codes.as_slice().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        codes: msg.codes.as_slice().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      codes: msg.codes.into(),
    }
  }
}


// Corresponds to discover__srv__HmsFaultLookup_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct HmsFaultLookup_Response {
    /// 与 codes 一一对应、同序
    pub faults: Vec<super::msg::HmsFaultInfo>,

}



impl Default for HmsFaultLookup_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::HmsFaultLookup_Response::default())
  }
}

impl rosidl_runtime_rs::Message for HmsFaultLookup_Response {
  type RmwMsg = super::srv::rmw::HmsFaultLookup_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        faults: msg.faults
          .into_iter()
          .map(|elem| super::msg::HmsFaultInfo::into_rmw_message(std::borrow::Cow::Owned(elem)).into_owned())
          .collect(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        faults: msg.faults
          .iter()
          .map(|elem| super::msg::HmsFaultInfo::into_rmw_message(std::borrow::Cow::Borrowed(elem)).into_owned())
          .collect(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      faults: msg.faults
          .into_iter()
          .map(super::msg::HmsFaultInfo::from_rmw_message)
          .collect(),
    }
  }
}


// Corresponds to discover__srv__MotionControl_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MotionControl_Request {
    /// 写服务的请求 ID（也是 operation_id）；查询可为空；也可放在 arguments_json 里
    pub request_id: std::string::String,

    /// 参数 JSON 对象；空串等同 {}
    pub arguments_json: std::string::String,

}



impl Default for MotionControl_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::MotionControl_Request::default())
  }
}

impl rosidl_runtime_rs::Message for MotionControl_Request {
  type RmwMsg = super::srv::rmw::MotionControl_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        request_id: msg.request_id.as_str().into(),
        arguments_json: msg.arguments_json.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        request_id: msg.request_id.as_str().into(),
        arguments_json: msg.arguments_json.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      request_id: msg.request_id.to_string(),
      arguments_json: msg.arguments_json.to_string(),
    }
  }
}


// Corresponds to discover__srv__MotionControl_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MotionControl_Response {
    /// 业务状态 200/202/400/404/409/503 等，不代表传输成败；409 业务拒绝也是正常送达的回复
    pub status_code: i32,

    /// 结果 JSON 对象（与旧 DeviceControl value 中的 JSON 相同；失败时含 error、message）
    pub result_json: std::string::String,

}



impl Default for MotionControl_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::MotionControl_Response::default())
  }
}

impl rosidl_runtime_rs::Message for MotionControl_Response {
  type RmwMsg = super::srv::rmw::MotionControl_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        status_code: msg.status_code,
        result_json: msg.result_json.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      status_code: msg.status_code,
        result_json: msg.result_json.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      status_code: msg.status_code,
      result_json: msg.result_json.to_string(),
    }
  }
}






#[link(name = "discover__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__discover__srv__HmsFaultLookup() -> *const std::ffi::c_void;
}

// Corresponds to discover__srv__HmsFaultLookup
#[allow(missing_docs, non_camel_case_types)]
pub struct HmsFaultLookup;

impl rosidl_runtime_rs::Service for HmsFaultLookup {
    type Request = HmsFaultLookup_Request;
    type Response = HmsFaultLookup_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__discover__srv__HmsFaultLookup() }
    }
}




#[link(name = "discover__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__discover__srv__MotionControl() -> *const std::ffi::c_void;
}

// Corresponds to discover__srv__MotionControl
#[allow(missing_docs, non_camel_case_types)]
pub struct MotionControl;

impl rosidl_runtime_rs::Service for MotionControl {
    type Request = MotionControl_Request;
    type Response = MotionControl_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__discover__srv__MotionControl() }
    }
}


