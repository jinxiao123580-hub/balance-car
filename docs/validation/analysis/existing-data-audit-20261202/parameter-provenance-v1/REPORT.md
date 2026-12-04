# 参数回显与在线残差分段完整性修复

修复只读桥接器漏掉MS参数的问题：旧正则只识别单字母，且忽略固件实际使用的`MS ok 数值`确认回复，可能将变更后的残差留在旧分段。现在完整PAR和ACK都保留MS，下一快帧触发模型分段重置；CTRL/PROFILE/FW及能力标记变化也重置。

新增完整性检查：P/D/O/K/I/N/S/L/X/Y/M/MS/T/U共14项有缺失时，保留可计算的预测与残差，但eligible_for_supervised_residual为false，并保存missing_parameters。参数回显完整也只代表学习候选的元数据门槛，model_generalization_validated仍为false。没有训练/启用新补偿器，没有修改冻结姿态模型或控制器。

PROFILE按完整字段匹配，PROFILE=90不会冒充PROFILE=9。SP目标和SAVED存储状态不作为配置边界。CSV与JSONL保留params、sources和controller_profile，CSV嵌套字段用JSON表达，以便后续按真实配置分组，不丢失参数来源。

36项离线测试全部通过，包含6项新的协议到残差分段检查。20项隔离本机API验收通过：36条人工记录全部标为offline_test，学习合格数为0；测试数据未发送到slave生产端。MS确认后的段号改变、旧预测失效、JSON格式的CSV字段往返均通过。

before-after-reproduction.json还记录了旧解析表达式与旧归档shadow的反例：MS为空、变更后残差仍有效、段号1→1；修复后MS为10.8→20、旧预测无效、段号1→2。旧本地桥接器没有完整冻结副本，因此before使用的是编辑前读取的准确解析表达式加“忽略MS ACK”夹具，并连接已有归档shadow；没有声称完整重跑一份旧桥接器。新版本则执行当前真实桥接代码。协议格式依据冻结固件cmd.cpp，参考路径和SHA256已保存。

slave更新前两次确认无活跃遥测，旧软件已备份。更新17个派生运行文件后，健康检查与所有文件哈希通过，服务PID1055438；生产端仍无遥测、无人工注入、无残差文件。冻结姿态模型SHA256与原值相同。只更新只读仿真软件，不包含原始CSV、固件C++、CAD或凭据上传。

本地蓝牙面板没有被重启或连接车辆；新桥接代码在用户下次自行启动面板时加载。历史JSONL未改写。主面板已有接收回调会把每行数据先交给只读观察器，因此实际MS确认格式可以到达修复后的解析器；本轮没有改动BLE发送或控制路径。

复现：test_parameter_provenance.py覆盖真实PAR/ACK边界，verify_parameter_provenance.py保存前后对照，check_api.py启动独立随机本机端口运行HTTP测试。source/保存本轮源文件，before/保存旧shadow和明确标注的旧解析表达式；verification.json、api-check-receipt.json、deployment-receipt.json记录实际验收范围。
