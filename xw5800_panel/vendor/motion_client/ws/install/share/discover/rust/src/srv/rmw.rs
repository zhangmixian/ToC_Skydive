#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};



#[link(name = "discover__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__discover__srv__HmsFaultLookup_Request() -> *const std::ffi::c_void;
}

#[link(name = "discover__rosidl_generator_c")]
extern "C" {
    fn discover__srv__HmsFaultLookup_Request__init(msg: *mut HmsFaultLookup_Request) -> bool;
    fn discover__srv__HmsFaultLookup_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<HmsFaultLookup_Request>, size: usize) -> bool;
    fn discover__srv__HmsFaultLookup_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<HmsFaultLookup_Request>);
    fn discover__srv__HmsFaultLookup_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<HmsFaultLookup_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<HmsFaultLookup_Request>) -> bool;
}

// Corresponds to discover__srv__HmsFaultLookup_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct HmsFaultLookup_Request {
    /// 完整故障码（0xDDDDMMMMIIFFLL，含等级）
    pub codes: rosidl_runtime_rs::Sequence<u64>,

}



impl Default for HmsFaultLookup_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !discover__srv__HmsFaultLookup_Request__init(&mut msg as *mut _) {
        panic!("Call to discover__srv__HmsFaultLookup_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for HmsFaultLookup_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { discover__srv__HmsFaultLookup_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { discover__srv__HmsFaultLookup_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { discover__srv__HmsFaultLookup_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for HmsFaultLookup_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for HmsFaultLookup_Request where Self: Sized {
  const TYPE_NAME: &'static str = "discover/srv/HmsFaultLookup_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__discover__srv__HmsFaultLookup_Request() }
  }
}


#[link(name = "discover__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__discover__srv__HmsFaultLookup_Response() -> *const std::ffi::c_void;
}

#[link(name = "discover__rosidl_generator_c")]
extern "C" {
    fn discover__srv__HmsFaultLookup_Response__init(msg: *mut HmsFaultLookup_Response) -> bool;
    fn discover__srv__HmsFaultLookup_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<HmsFaultLookup_Response>, size: usize) -> bool;
    fn discover__srv__HmsFaultLookup_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<HmsFaultLookup_Response>);
    fn discover__srv__HmsFaultLookup_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<HmsFaultLookup_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<HmsFaultLookup_Response>) -> bool;
}

// Corresponds to discover__srv__HmsFaultLookup_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct HmsFaultLookup_Response {
    /// 与 codes 一一对应、同序
    pub faults: rosidl_runtime_rs::Sequence<super::super::msg::rmw::HmsFaultInfo>,

}



impl Default for HmsFaultLookup_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !discover__srv__HmsFaultLookup_Response__init(&mut msg as *mut _) {
        panic!("Call to discover__srv__HmsFaultLookup_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for HmsFaultLookup_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { discover__srv__HmsFaultLookup_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { discover__srv__HmsFaultLookup_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { discover__srv__HmsFaultLookup_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for HmsFaultLookup_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for HmsFaultLookup_Response where Self: Sized {
  const TYPE_NAME: &'static str = "discover/srv/HmsFaultLookup_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__discover__srv__HmsFaultLookup_Response() }
  }
}


#[link(name = "discover__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__discover__srv__MotionControl_Request() -> *const std::ffi::c_void;
}

#[link(name = "discover__rosidl_generator_c")]
extern "C" {
    fn discover__srv__MotionControl_Request__init(msg: *mut MotionControl_Request) -> bool;
    fn discover__srv__MotionControl_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<MotionControl_Request>, size: usize) -> bool;
    fn discover__srv__MotionControl_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<MotionControl_Request>);
    fn discover__srv__MotionControl_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<MotionControl_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<MotionControl_Request>) -> bool;
}

// Corresponds to discover__srv__MotionControl_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MotionControl_Request {
    /// 写服务的请求 ID（也是 operation_id）；查询可为空；也可放在 arguments_json 里
    pub request_id: rosidl_runtime_rs::String,

    /// 参数 JSON 对象；空串等同 {}
    pub arguments_json: rosidl_runtime_rs::String,

}



impl Default for MotionControl_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !discover__srv__MotionControl_Request__init(&mut msg as *mut _) {
        panic!("Call to discover__srv__MotionControl_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for MotionControl_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { discover__srv__MotionControl_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { discover__srv__MotionControl_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { discover__srv__MotionControl_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for MotionControl_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for MotionControl_Request where Self: Sized {
  const TYPE_NAME: &'static str = "discover/srv/MotionControl_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__discover__srv__MotionControl_Request() }
  }
}


#[link(name = "discover__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__discover__srv__MotionControl_Response() -> *const std::ffi::c_void;
}

#[link(name = "discover__rosidl_generator_c")]
extern "C" {
    fn discover__srv__MotionControl_Response__init(msg: *mut MotionControl_Response) -> bool;
    fn discover__srv__MotionControl_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<MotionControl_Response>, size: usize) -> bool;
    fn discover__srv__MotionControl_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<MotionControl_Response>);
    fn discover__srv__MotionControl_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<MotionControl_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<MotionControl_Response>) -> bool;
}

// Corresponds to discover__srv__MotionControl_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MotionControl_Response {
    /// 业务状态 200/202/400/404/409/503 等，不代表传输成败；409 业务拒绝也是正常送达的回复
    pub status_code: i32,

    /// 结果 JSON 对象（与旧 DeviceControl value 中的 JSON 相同；失败时含 error、message）
    pub result_json: rosidl_runtime_rs::String,

}



impl Default for MotionControl_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !discover__srv__MotionControl_Response__init(&mut msg as *mut _) {
        panic!("Call to discover__srv__MotionControl_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for MotionControl_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { discover__srv__MotionControl_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { discover__srv__MotionControl_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { discover__srv__MotionControl_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for MotionControl_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for MotionControl_Response where Self: Sized {
  const TYPE_NAME: &'static str = "discover/srv/MotionControl_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__discover__srv__MotionControl_Response() }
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


