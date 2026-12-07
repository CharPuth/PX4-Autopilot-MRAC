#include <gtest/gtest.h>

#include <uORB/Publication.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/topics/parameter_update.h>

namespace
{
hrt_abstime simulated_time_us{0}; ///< 仅本测试进程使用的确定性开机时钟，不修改系统时钟。
}

/** 功能：为本测试可执行文件替换 HRT 读时钟，使启动边界测试无需真实等待。
 * 输入输出参数：无输入；返回 simulated_time_us，单位微秒。
 * 用法：仅通过本测试目标的 --wrap=hrt_absolute_time 链接选项启用。
 */
extern "C" hrt_abstime __wrap_hrt_absolute_time()
{
	return simulated_time_us;
}

class ObservableInterval : public uORB::SubscriptionInterval
{
public:
	/** 功能：建立可检查内部限频状态的真实 uORB 订阅。
	 * 输入输出参数：interval_us 为限频间隔；id 为话题，默认参数通知。
	 * 用法：仅用于测试，继承实际 copy/update 实现，不替换其算法。
	 */
	explicit ObservableInterval(uint32_t interval_us, ORB_ID id = ORB_ID::parameter_update) :
		SubscriptionInterval(id, interval_us) {}

	/** 功能：读取限频时间戳。输入输出参数：无；返回微秒时间戳。用法：检查范围不变量。 */
	hrt_abstime lastUpdate() const { return _last_update; }

	/** 功能：绕过限频只检查底层是否有未读消息。
	 * 输入输出参数：无；返回有无未读消息。
	 * 用法：区分消息缺失和时间限频阻挡，不消费消息。
	 */
	bool rawUpdated() { return _subscription.updated(); }
};

/** 功能：复现 PX4IO 在开机不足 1 秒强制 copy 后，再也收不到通知的问题。
 * 输入输出参数：无；断言真实订阅状态和读取结果。
 * 用法：运行 functional-SubscriptionInterval，旧实现应在此用例失败。
 */
TEST(SubscriptionInterval, ForcedEarlyCopyAllowsLaterUpdates)
{
	uORB::Publication<parameter_update_s> publisher{ORB_ID(parameter_update)};
	ObservableInterval subscription{1'000'000};
	parameter_update_s message{};
	message.instance = 192;
	message.timestamp = 261488;
	simulated_time_us = 334329; // 实机日志中的首次刷新时间，远早于 1 秒限频间隔。
	ASSERT_TRUE(publisher.publish(message));
	parameter_update_s received{};
	ASSERT_TRUE(subscription.copy(&received)); // PX4IO 的 _param_update_force 可跳过 updated 门控。
	EXPECT_LE(subscription.lastUpdate(), simulated_time_us);
	EXPECT_EQ(subscription.lastUpdate(), simulated_time_us);

	simulated_time_us = 57350845;
	message.instance = 193;
	message.timestamp = simulated_time_us;
	ASSERT_TRUE(publisher.publish(message));
	simulated_time_us = 77306238;
	ASSERT_TRUE(subscription.rawUpdated());
	EXPECT_TRUE(subscription.update(&received));
	EXPECT_EQ(received.instance, 193u);
	EXPECT_FALSE(subscription.rawUpdated());
}

/** 功能：覆盖 now 为 0、略小于/等于/略大于间隔时的限频时间戳范围。
 * 输入输出参数：无；输出各边界断言。
 * 用法：确保 copy 从不把历史时间写成未来值，且不落后超过一个周期。
 */
TEST(SubscriptionInterval, StartupBoundaries)
{
	uORB::Publication<parameter_update_s> publisher{ORB_ID(parameter_update)};

	for (hrt_abstime now : {0ULL, 1ULL, 999999ULL, 1000000ULL, 1000001ULL}) {
		SCOPED_TRACE(now);
		simulated_time_us = now;
		ObservableInterval subscription{1'000'000};
		parameter_update_s message{};
		ASSERT_TRUE(publisher.publish(message));
		ASSERT_TRUE(subscription.copy(&message));
		EXPECT_LE(subscription.lastUpdate(), now);
		EXPECT_LE(now - subscription.lastUpdate(), 1'000'000u);
	}
}

/** 功能：验证正常限频仍有效，间隔内的新通知不会被检查动作消费。
 * 输入输出参数：无；输出截止时间之前/时刻的断言。
 * 用法：防止修复下溢时意外取消限频或丢弃消息。
 */
TEST(SubscriptionInterval, ThrottleKeepsPendingNotification)
{
	uORB::Publication<parameter_update_s> publisher{ORB_ID(parameter_update)};
	ObservableInterval subscription{1'000'000};
	subscription.set_last_update(1'000'000);
	simulated_time_us = 2'000'000;
	parameter_update_s message{};
	ASSERT_TRUE(publisher.publish(message));
	ASSERT_TRUE(subscription.update(&message));
	EXPECT_EQ(subscription.lastUpdate(), simulated_time_us);

	simulated_time_us = 2'400'000;
	message.instance = 1;
	ASSERT_TRUE(publisher.publish(message));
	EXPECT_FALSE(subscription.update(&message));
	EXPECT_TRUE(subscription.rawUpdated());
	simulated_time_us = 2'999'999;
	EXPECT_FALSE(subscription.updated());
	simulated_time_us = 3'000'000;
	EXPECT_TRUE(subscription.update(&message));
	EXPECT_EQ(message.instance, 1u);
	EXPECT_EQ(subscription.lastUpdate(), simulated_time_us);
}

/** 功能：验证长时间未读取后的相位追赶仍受一个间隔限制。
 * 输入输出参数：无；输出时间戳和限频断言。
 * 用法：保留原有非启动阶段的调度语义。
 */
TEST(SubscriptionInterval, LongPauseBoundsCatchUp)
{
	uORB::Publication<parameter_update_s> publisher{ORB_ID(parameter_update)};
	ObservableInterval subscription{1'000'000};
	subscription.set_last_update(1'000'000);
	simulated_time_us = 10'000'000;
	parameter_update_s message{};
	ASSERT_TRUE(publisher.publish(message));
	ASSERT_TRUE(subscription.update(&message));
	EXPECT_EQ(subscription.lastUpdate(), 9'000'000u);
	ASSERT_TRUE(publisher.publish(message));
	ASSERT_TRUE(subscription.update(&message));
	EXPECT_EQ(subscription.lastUpdate(), 10'000'000u);
	ASSERT_TRUE(publisher.publish(message));
	EXPECT_FALSE(subscription.updated());
}

/** 功能：验证零间隔允许连续更新。
 * 输入输出参数：无；输出同一时刻两次发布/读取的断言。
 * 用法：保证不需要限频的订阅不受修复影响。
 */
TEST(SubscriptionInterval, ZeroInterval)
{
	simulated_time_us = 0;
	uORB::Publication<parameter_update_s> publisher{ORB_ID(parameter_update)};
	ObservableInterval subscription{0};
	parameter_update_s message{};

	for (unsigned i = 0; i < 2; ++i) {
		ASSERT_TRUE(publisher.publish(message));
		EXPECT_TRUE(subscription.update(&message));
		EXPECT_EQ(subscription.lastUpdate(), 0u);
	}
}

/** 功能：验证读取失败时不更新限频时间戳。
 * 输入输出参数：无；输出失败返回值及原时间戳断言。
 * 用法：使用无效话题构造确定性的失败读取。
 */
TEST(SubscriptionInterval, FailedCopyKeepsTimestamp)
{
	simulated_time_us = 334329;
	ObservableInterval subscription{1'000'000, ORB_ID::INVALID};
	parameter_update_s message{};
	EXPECT_FALSE(subscription.copy(&message));
	EXPECT_EQ(subscription.lastUpdate(), 0u);
}
