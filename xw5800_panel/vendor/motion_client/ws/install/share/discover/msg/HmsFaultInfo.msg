# 一个 HMS 故障码的查询结果（hms_core 的 /hms/fault_lookup 服务返回）
# 完整码格式 0xDDDDMMMMIIFFLL：domain(16) module(16) object(8) fault(8) level(8)

uint8 STATUS_OK=0             # 查到，以下名称和文案有效
uint8 STATUS_UNKNOWN=1        # 码合法，但目录里没有
uint8 STATUS_INVALID_CODE=2   # 码非法（保留位非零，或某段为 0）
# 调用方遇到不认识的 status 取值，一律按"没查到"处理；以后可往后追加新状态

uint64 code                   # 原样回传请求中的码
uint8 status
string domain_name            # 以下仅 status == STATUS_OK 时有效，否则为空串
string module_name
string object_name
string fault_name
string meaning                # 英文，取自 hms-catalog
string action                 # 英文，取自 hms-catalog
