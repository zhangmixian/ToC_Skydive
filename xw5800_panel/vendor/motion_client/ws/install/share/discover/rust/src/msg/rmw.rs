#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};


#[link(name = "discover__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__discover__msg__LidarScanPoints() -> *const std::ffi::c_void;
}

#[link(name = "discover__rosidl_generator_c")]
extern "C" {
    fn discover__msg__LidarScanPoints__init(msg: *mut LidarScanPoints) -> bool;
    fn discover__msg__LidarScanPoints__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<LidarScanPoints>, size: usize) -> bool;
    fn discover__msg__LidarScanPoints__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<LidarScanPoints>);
    fn discover__msg__LidarScanPoints__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<LidarScanPoints>, out_seq: *mut rosidl_runtime_rs::Sequence<LidarScanPoints>) -> bool;
}

// Corresponds to discover__msg__LidarScanPoints
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// 一整圈雷达点云，逐点携带真实角度和采样时间，不做栅格化。
///
/// 数组等长，按采样时间顺序排列：time_offset_us 单调递增；angles 为 ROS 约定
/// （逆时针为正，0 = 雷达 x 轴），顺时针雷达使 angles 递减并在 0/2π 处回绕。

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct LidarScanPoints {
    /// stamp 为本圈第一个点的采样时间
    pub header: std_msgs::msg::rmw::Header,

    /// MCU 圈序号，与 LIDAR_SCAN_SEGMENT.rev_seq 一致
    pub rev_seq: u32,

    /// 各数组长度，便于校验
    pub point_count: u32,

    /// 本圈周期
    pub scan_time: f32,

    /// 距离，无效点为 +inf
    pub ranges: rosidl_runtime_rs::Sequence<f32>,

    /// 逐点角度，范围 [0, 2π)
    pub angles: rosidl_runtime_rs::Sequence<f32>,

    /// 相对 header.stamp 的采样时间偏移，单调递增
    pub time_offset_us: rosidl_runtime_rs::Sequence<u32>,

    /// 原始强度 0..255
    pub intensities: rosidl_runtime_rs::Sequence<u8>,

}



impl Default for LidarScanPoints {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !discover__msg__LidarScanPoints__init(&mut msg as *mut _) {
        panic!("Call to discover__msg__LidarScanPoints__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for LidarScanPoints {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { discover__msg__LidarScanPoints__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { discover__msg__LidarScanPoints__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { discover__msg__LidarScanPoints__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for LidarScanPoints {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for LidarScanPoints where Self: Sized {
  const TYPE_NAME: &'static str = "discover/msg/LidarScanPoints";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__discover__msg__LidarScanPoints() }
  }
}


#[link(name = "discover__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__discover__msg__HmsFaultInfo() -> *const std::ffi::c_void;
}

#[link(name = "discover__rosidl_generator_c")]
extern "C" {
    fn discover__msg__HmsFaultInfo__init(msg: *mut HmsFaultInfo) -> bool;
    fn discover__msg__HmsFaultInfo__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<HmsFaultInfo>, size: usize) -> bool;
    fn discover__msg__HmsFaultInfo__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<HmsFaultInfo>);
    fn discover__msg__HmsFaultInfo__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<HmsFaultInfo>, out_seq: *mut rosidl_runtime_rs::Sequence<HmsFaultInfo>) -> bool;
}

// Corresponds to discover__msg__HmsFaultInfo
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// 一个 HMS 故障码的查询结果（hms_core 的 /hms/fault_lookup 服务返回）
/// 完整码格式 0xDDDDMMMMIIFFLL：domain(16) module(16) object(8) fault(8) level(8)

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct HmsFaultInfo {
    /// 调用方遇到不认识的 status 取值，一律按"没查到"处理；以后可往后追加新状态
    /// 原样回传请求中的码
    pub code: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub status: u8,

    /// 以下仅 status == STATUS_OK 时有效，否则为空串
    pub domain_name: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub module_name: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub object_name: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub fault_name: rosidl_runtime_rs::String,

    /// 英文，取自 hms-catalog
    pub meaning: rosidl_runtime_rs::String,

    /// 英文，取自 hms-catalog
    pub action: rosidl_runtime_rs::String,

}

impl HmsFaultInfo {
    /// 查到，以下名称和文案有效
    pub const STATUS_OK: u8 = 0;

    /// 码合法，但目录里没有
    pub const STATUS_UNKNOWN: u8 = 1;

    /// 码非法（保留位非零，或某段为 0）
    pub const STATUS_INVALID_CODE: u8 = 2;

}


impl Default for HmsFaultInfo {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !discover__msg__HmsFaultInfo__init(&mut msg as *mut _) {
        panic!("Call to discover__msg__HmsFaultInfo__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for HmsFaultInfo {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { discover__msg__HmsFaultInfo__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { discover__msg__HmsFaultInfo__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { discover__msg__HmsFaultInfo__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for HmsFaultInfo {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for HmsFaultInfo where Self: Sized {
  const TYPE_NAME: &'static str = "discover/msg/HmsFaultInfo";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__discover__msg__HmsFaultInfo() }
  }
}


