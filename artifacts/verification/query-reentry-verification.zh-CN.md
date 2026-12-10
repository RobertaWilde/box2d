# 查询回调重入保护组件验收记录

## 交付文件

- `src/query_reentry.h` / `src/query_reentry.c`：线程本地有界重入栈、同世界深度限制、固定 32 帧记录上限、延迟销毁队列和可观测计数。
- `src/physics_world.c`：七个物理查询入口全部接入守卫；`OverlapShape` / `CastShape` 快照查询几何；最外层查询结束后排空延迟销毁。
- `src/body.c` / `src/shape.c` / `src/physics_world.c`：回调内销毁 body、shape、world 时入队，不在活动 BVH 遍历中直接改写结构。
- `test/test_query_reentry.c`：组件边界、有界嵌套、超深拒绝、三类销毁、查询条件篡改、错误返回、8 线程并发和开销冒烟测试。
- `benchmark/query_reentry_bench.c`：与无守卫的等价旧遍历路径对比，`--check` 执行 1.05 倍门禁。
- `build.zig`：将新组件和测试加入 Zig 显式源文件清单；CMake、Package.swift（目录源）自动覆盖。
- `docs/best_practices.md`：说明新的重入限制和延迟销毁契约。

## 需求映射

- 单层查询：正常获取/释放一帧，既有结果与完整测试套件不变。
- 嵌套查询：同一世界允许到 `B2_QUERY_REENTRY_MAX_WORLD_DEPTH=8`；第 9 层返回零统计并增加 `depthRejections` 和日志。
- 超深嵌套：测试请求 10000 层；固定数组 `B2_QUERY_REENTRY_CAPACITY=32` 保证不越界，超限返回 `REJECT_DEPTH` / `REJECT_CAPACITY`。
- 回调中销毁对象：shape/body/world 操作进入线程本地 FIFO 队列；查询期间树和稀疏数组保持稳定，最外层 `End` 后按序执行；世界代次校验跳过失效后续操作。
- 回调修改查询条件：`OverlapShape` 和 `CastShape` 使用入口快照；测试在回调中把 proxy count 改为 1000000、filter mask 改为 0，查询仍按初始条件完成。
- 可观测拒绝：线程统计包含 `depthRejections`、`capacityRejections`、`invalidCalls`、`deferredOperations`、`deferredAllocationFailures`；拒绝路径同时调用 Box2D 日志。
- 多线程：重入栈和延迟队列均为 `_Thread_local`，无共享可变重入状态、无互斥锁，因此无数据竞争和锁顺序死锁；8 线程 × 100 次全命中查询由 TSan 验证。
- 性能：热路径每查询仅一次栈获取/释放和空队列检查；逐回调检查已移除。Release A/B 中当前库与 `bc7f863` 基线公共查询的最佳轮次比值约 0.97–1.00；仓库基准最佳比值约 0.99–1.00，门禁通过。

## 已执行验证

```bash
cmake --build build --target test -j4
build/bin/test QueryReentryTest
build/bin/test

cmake -S . -B build-asan -G Ninja -DCMAKE_BUILD_TYPE=Debug -DBOX2D_SANITIZE=ON
cmake --build build-asan --target test -j4
ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 UBSAN_OPTIONS=halt_on_error=1 \
  build-asan/bin/test QueryReentryTest

cmake -S . -B build-tsan -G Ninja -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_C_FLAGS='-fsanitize=thread -g -O1' \
  -DCMAKE_CXX_FLAGS='-fsanitize=thread -g -O1' \
  -DCMAKE_EXE_LINKER_FLAGS='-fsanitize=thread'
cmake --build build-tsan --target test -j4
TSAN_OPTIONS='halt_on_error=1:second_deadlock_stack=1' \
  build-tsan/bin/test QueryReentryTest

cmake -S . -B build-release -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DBOX2D_BENCHMARKS=ON -DBOX2D_UNIT_TESTS=ON \
  -DBOX2D_COMPILE_WARNING_AS_ERROR=ON
cmake --build build-release --target query_reentry_bench test -j4
build-release/bin/test QueryReentryTest
build-release/bin/query_reentry_bench --check
```

结果：

- `QueryReentryTest`：13 个 subtest 全部通过。
- 完整 Debug `test`：全部通过（约 30 s）。
- ASan + UBSan `QueryReentryTest`：通过，无 AddressSanitizer / runtime error / leak 报告。
- TSan `QueryReentryTest`：通过，无 data race / deadlock 报告。
- Release 警告即错误构建：通过。
- `query_reentry_bench --check`：退出码 0；高负载机器上中位数有调度噪声，最佳比值仍低于 1.05。
- 原始崩溃复现程序在 ASan 最终库上运行单层、单次嵌套、销毁 shape/body/world 五个场景均退出码 0；销毁世界场景在基线版本曾稳定 SIGSEGV。

日志保存在本目录：`query-reentry-unit-debug.log`、`full-unit-debug.log`、`query-reentry-asan.log`、
`query-reentry-tsan.log`、`query-reentry-bench.log`、`query-reentry-baseline-ab.log`。
