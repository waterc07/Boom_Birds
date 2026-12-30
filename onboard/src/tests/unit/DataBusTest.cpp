#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "common/types/DataHeader.hpp"
#include "common/types/Sample.hpp"
#include "common/types/Time.hpp"
#include "runtime/databus/EventQueue.hpp"
#include "runtime/databus/LatestValue.hpp"
#include "runtime/databus/RingBuffer.hpp"

namespace boomBirds {
namespace {

[[nodiscard]] RuntimeTime at(double secondsValue) { return RuntimeTime::fromSeconds(secondsValue); }

DataHeader makeHeader(double sampleSeconds, std::uint32_t sourceId = 7, bool valid = true) {
    DataHeader header;
    header.sampleTime = at(sampleSeconds);
    header.receiveTime = at(sampleSeconds + 0.25);
    header.publishTime = at(sampleSeconds + 0.5);
    header.sourceId = sourceId;
    header.epoch = 3;
    header.sessionId = 11;
    header.valid = valid;
    return header;
}

struct Payload {
    int id{0};
    std::string text;
};

std::int64_t elapsedMs(std::chrono::steady_clock::duration duration) {
    return std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();
}

void waitUntilTrue(const std::atomic<bool>& flag) {
    while (!flag.load(std::memory_order_acquire)) {
        std::this_thread::yield();
    }
}

}  // namespace

// ---------------------------------------------------------------------------
// LatestValue<T>
// ---------------------------------------------------------------------------

TEST(LatestValueTest, EmptyContainerReturnsNoSample) {
    LatestValue<int> latest;
    EXPECT_FALSE(latest.readLatest().has_value());
    Sample<int> out;
    out.value = 42;
    out.header.sequence = 99;
    EXPECT_FALSE(latest.read(out));
    EXPECT_EQ(out.value, 42);
    EXPECT_EQ(out.header.sequence, 99u);
    EXPECT_FALSE(latest.hasWriter());
    EXPECT_FALSE(latest.writerThread().has_value());
    EXPECT_EQ(latest.lastSequence(), 0u);
    EXPECT_EQ(latest.publishedCount(), 0u);
}

TEST(LatestValueTest, PublishAssignsSequenceAndPreservesProducerHeader) {
    LatestValue<Payload> latest;
    DataHeader header = makeHeader(1.0, 7);
    header.publishTime = at(1.25);
    header.sequence = 500;  // 调用者提供的 sequence 会被自动分配覆盖
    const Payload firstValue{1, "first"};
    latest.publish(firstValue, header);  // 拷贝重载，不移动源对象
    EXPECT_EQ(firstValue.id, 1);
    EXPECT_EQ(firstValue.text, "first");
    EXPECT_TRUE(latest.hasWriter());
    ASSERT_TRUE(latest.writerThread().has_value());
    EXPECT_EQ(*latest.writerThread(), std::this_thread::get_id());
    EXPECT_EQ(latest.publishedCount(), 1u);
    EXPECT_EQ(latest.lastSequence(), 1u);
    const auto first = latest.readLatest();
    ASSERT_TRUE(first.has_value());
    EXPECT_EQ(first->value.id, 1);
    EXPECT_EQ(first->value.text, "first");
    EXPECT_EQ(first->header.sequence, 1u);
    EXPECT_EQ(first->header.publishTime.nanoseconds(), at(1.25).nanoseconds());
    EXPECT_EQ(first->header.sampleTime.nanoseconds(), header.sampleTime.nanoseconds());
    EXPECT_EQ(first->header.receiveTime.nanoseconds(), header.receiveTime.nanoseconds());
    EXPECT_EQ(first->header.sourceId, 7u);
    EXPECT_EQ(first->header.epoch, 3u);
    EXPECT_EQ(first->header.sessionId, 11u);
    EXPECT_TRUE(first->header.valid);
    // header 按值传递，调用者的 sequence 不被改写。
    EXPECT_EQ(header.sequence, 500u);

    // 第二次 publish（移动重载）：publishTime 保持调用者提供的 0；容器不读取系统时钟。
    DataHeader secondHeader = makeHeader(2.0, 8);
    secondHeader.publishTime = RuntimeTime{};
    secondHeader.sequence = 0;
    latest.publish(Payload{2, "second"}, secondHeader);
    const auto second = latest.readLatest();
    ASSERT_TRUE(second.has_value());
    EXPECT_EQ(second->value.id, 2);
    EXPECT_EQ(second->value.text, "second");
    EXPECT_EQ(second->header.sequence, 2u);
    EXPECT_EQ(second->header.publishTime.nanoseconds(), 0);
    EXPECT_EQ(second->header.sourceId, 8u);
    EXPECT_EQ(latest.publishedCount(), 2u);
    EXPECT_EQ(latest.lastSequence(), 2u);

    // read() 快照与容器状态隔离；修改读出的拷贝不影响容器。
    Sample<Payload> out;
    EXPECT_TRUE(latest.read(out));
    EXPECT_EQ(out.value.id, 2);
    out.value.id = 999;
    const auto stillSecond = latest.readLatest();
    ASSERT_TRUE(stillSecond.has_value());
    EXPECT_EQ(stillSecond->value.id, 2);
    EXPECT_EQ(stillSecond->header.sequence, 2u);
}

TEST(LatestValueTest, OtherThreadsThrowLogicErrorUntilResetWriter) {
    LatestValue<int> latest;
    const DataHeader header = makeHeader(0.0);
    latest.publish(1, header);
    std::atomic<bool> otherThrew{false};
    std::thread other([&] {
        try {
            latest.publish(2, header);
        } catch (const std::logic_error&) {
            otherThrew.store(true, std::memory_order_release);
        }
    });
    other.join();
    EXPECT_TRUE(otherThrew.load());
    EXPECT_EQ(latest.publishedCount(), 1u);
    EXPECT_EQ(latest.lastSequence(), 1u);
    {
        const auto current = latest.readLatest();
        ASSERT_TRUE(current.has_value());
        EXPECT_EQ(current->value, 1);
    }
    // 原 writer 线程（当前线程）仍可继续发布。
    latest.publish(3, header);
    EXPECT_EQ(latest.lastSequence(), 2u);
    EXPECT_EQ(latest.publishedCount(), 2u);

    // resetWriter 只解除绑定：最新值与 sequence 保留，序列不回退。
    latest.resetWriter();
    EXPECT_FALSE(latest.hasWriter());
    EXPECT_FALSE(latest.writerThread().has_value());
    EXPECT_EQ(latest.lastSequence(), 2u);
    EXPECT_EQ(latest.publishedCount(), 2u);
    {
        const auto kept = latest.readLatest();
        ASSERT_TRUE(kept.has_value());
        EXPECT_EQ(kept->value, 3);
        EXPECT_EQ(kept->header.sequence, 2u);
    }

    // 新线程重新绑定并续接 sequence。
    std::atomic<bool> replacementPublished{false};
    std::thread replacement([&] {
        try {
            latest.publish(4, header);
            replacementPublished.store(true, std::memory_order_release);
        } catch (const std::logic_error&) {
        }
    });
    replacement.join();
    EXPECT_TRUE(replacementPublished.load());
    EXPECT_TRUE(latest.hasWriter());
    EXPECT_EQ(latest.lastSequence(), 3u);
    {
        const auto third = latest.readLatest();
        ASSERT_TRUE(third.has_value());
        EXPECT_EQ(third->value, 4);
        EXPECT_EQ(third->header.sequence, 3u);
    }
    // 旧 writer（当前线程）现在被拒绝；失败写入不改变状态。
    EXPECT_THROW(latest.publish(5, header), std::logic_error);
    EXPECT_EQ(latest.lastSequence(), 3u);
    EXPECT_EQ(latest.publishedCount(), 3u);
    {
        const auto unchanged = latest.readLatest();
        ASSERT_TRUE(unchanged.has_value());
        EXPECT_EQ(unchanged->value, 4);
    }
    latest.resetWriter();
}

TEST(LatestValueTest, ConcurrentFirstPublishBindsExactlyOneWriter) {
    LatestValue<int> latest;
    const DataHeader header = makeHeader(0.0);
    std::atomic<int> ready{0};
    std::atomic<bool> start{false};
    bool okA = false;
    bool okB = false;
    int errA = 0;
    int errB = 0;
    auto attempt = [&](int value, bool& ok, int& errors) {
        ready.fetch_add(1, std::memory_order_release);
        while (!start.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
        try {
            latest.publish(value, header);
            ok = true;
        } catch (const std::logic_error&) {
            ++errors;
        }
    };
    std::thread a(attempt, 1, std::ref(okA), std::ref(errA));
    std::thread b(attempt, 2, std::ref(okB), std::ref(errB));
    while (ready.load(std::memory_order_acquire) < 2) {
        std::this_thread::yield();
    }
    start.store(true, std::memory_order_release);
    a.join();
    b.join();
    EXPECT_EQ(static_cast<int>(okA) + static_cast<int>(okB), 1);
    EXPECT_EQ(errA + errB, 1);
    EXPECT_EQ(latest.publishedCount(), 1u);
    EXPECT_EQ(latest.lastSequence(), 1u);
    const auto sample = latest.readLatest();
    ASSERT_TRUE(sample.has_value());
    EXPECT_EQ(sample->header.sequence, 1u);
    // 任一竞争线程都可能先绑定 writer；sequence 总是 1，value 与获胜者一致。
    EXPECT_EQ(sample->value, okA ? 1 : 2);
}

TEST(LatestValueTest, ConcurrentReadersSeeConsistentSnapshots) {
    LatestValue<int> latest;
    constexpr int kReaders = 3;
    constexpr int kSamples = 20000;
    std::atomic<int> ready{0};
    std::atomic<bool> stop{false};
    std::atomic<int> reads{0};
    std::atomic<int> errors{0};
    std::vector<std::thread> readers;
    readers.reserve(kReaders);
    for (int r = 0; r < kReaders; ++r) {
        readers.emplace_back([&, r] {
            int lastSequence = 0;
            bool sawFirst = false;
            while (!stop.load(std::memory_order_acquire)) {
                int value = -1;
                int sequence = 0;
                if ((r % 2) == 0) {
                    const auto sample = latest.readLatest();
                    if (sample.has_value()) {
                        value = sample->value;
                        sequence = static_cast<int>(sample->header.sequence);
                    }
                } else {
                    Sample<int> out;
                    if (latest.read(out)) {
                        value = out.value;
                        sequence = static_cast<int>(out.header.sequence);
                    }
                }
                if (sequence != 0) {
                    if (value != sequence || sequence < lastSequence) {
                        errors.fetch_add(1, std::memory_order_relaxed);
                    }
                    lastSequence = sequence;
                    reads.fetch_add(1, std::memory_order_relaxed);
                    if (!sawFirst) {
                        sawFirst = true;
                        ready.fetch_add(1, std::memory_order_release);
                    }
                }
            }
        });
    }
    latest.publish(1, makeHeader(0.0));
    while (ready.load(std::memory_order_acquire) < kReaders) {
        std::this_thread::yield();
    }
    DataHeader header = makeHeader(0.0);
    for (int i = 2; i <= kSamples; ++i) {
        header.sampleTime = RuntimeTime::fromNanoseconds(static_cast<std::int64_t>(i));
        header.publishTime = header.sampleTime;
        latest.publish(i, header);
    }
    stop.store(true, std::memory_order_release);
    for (auto& reader : readers) {
        reader.join();
    }
    EXPECT_EQ(errors.load(), 0);
    EXPECT_GE(reads.load(), kReaders);
    EXPECT_EQ(latest.publishedCount(), static_cast<std::uint64_t>(kSamples));
    EXPECT_EQ(latest.lastSequence(), static_cast<std::uint64_t>(kSamples));
    const auto finalSample = latest.readLatest();
    ASSERT_TRUE(finalSample.has_value());
    EXPECT_EQ(finalSample->value, kSamples);
    EXPECT_EQ(finalSample->header.sequence, static_cast<std::uint64_t>(kSamples));
}

// ---------------------------------------------------------------------------
// RingBuffer<T>
// ---------------------------------------------------------------------------

TEST(RingBufferTest, RejectsZeroCapacity) {
    EXPECT_THROW(RingBuffer<int>{0}, std::invalid_argument);
}

TEST(RingBufferTest, PushAutoAssignsSequenceAndPreservesProducerHeader) {
    RingBuffer<Payload> buffer(2);
    DataHeader header = makeHeader(10.0, 9);
    header.sequence = 123;
    header.publishTime = at(11.0);
    EXPECT_TRUE(buffer.push(Payload{1, "first"}, header));
    const auto first = buffer.snapshot();
    ASSERT_EQ(first.size(), 1u);
    EXPECT_EQ(first[0].value.id, 1);
    EXPECT_EQ(first[0].header.sequence, 1u);
    EXPECT_EQ(first[0].header.publishTime.nanoseconds(), at(11.0).nanoseconds());
    EXPECT_EQ(first[0].header.sampleTime.nanoseconds(), at(10.0).nanoseconds());
    EXPECT_EQ(first[0].header.sourceId, 9u);
    EXPECT_EQ(first[0].header.epoch, 3u);
    EXPECT_EQ(first[0].header.sessionId, 11u);
    EXPECT_TRUE(first[0].header.valid);
    // header 按值传递，调用者对象不被修改。
    EXPECT_EQ(header.sequence, 123u);

    // 拷贝重载保留源对象。
    Payload payload{2, "lvalue"};
    EXPECT_TRUE(buffer.push(payload, makeHeader(12.0)));
    EXPECT_EQ(payload.id, 2);
    EXPECT_EQ(payload.text, "lvalue");
    const auto second = buffer.snapshot();
    ASSERT_EQ(second.size(), 2u);
    EXPECT_EQ(second[1].value.id, 2);
    EXPECT_EQ(second[1].value.text, "lvalue");
    EXPECT_EQ(second[1].header.sequence, 2u);
}

TEST(RingBufferTest, PushPreservesArrivalOrderAndDropsOldestWhenFull) {
    RingBuffer<Payload> buffer(3);
    EXPECT_EQ(buffer.capacity(), 3u);
    EXPECT_EQ(buffer.size(), 0u);
    EXPECT_EQ(buffer.droppedCount(), 0u);
    EXPECT_EQ(buffer.lastSequence(), 0u);
    EXPECT_FALSE(buffer.latest().has_value());
    EXPECT_TRUE(buffer.snapshot().empty());
    EXPECT_FALSE(buffer.findNearest(at(0.0)).has_value());

    EXPECT_TRUE(buffer.push(Payload{1, "one"}, makeHeader(1.0)));
    EXPECT_TRUE(buffer.push(Payload{2, "two"}, makeHeader(2.0)));
    EXPECT_TRUE(buffer.push(Payload{3, "three"}, makeHeader(3.0)));
    EXPECT_EQ(buffer.size(), 3u);
    EXPECT_EQ(buffer.droppedCount(), 0u);
    EXPECT_EQ(buffer.lastSequence(), 3u);

    // 满后丢最旧（1），保留 2,3,4。
    EXPECT_TRUE(buffer.push(Payload{4, "four"}, makeHeader(4.0)));
    EXPECT_EQ(buffer.size(), 3u);
    EXPECT_EQ(buffer.droppedCount(), 1u);
    EXPECT_EQ(buffer.lastSequence(), 4u);
    const auto items = buffer.snapshot();
    ASSERT_EQ(items.size(), 3u);
    EXPECT_EQ(items[0].value.id, 2);
    EXPECT_EQ(items[0].header.sequence, 2u);
    EXPECT_EQ(items[1].value.id, 3);
    EXPECT_EQ(items[1].header.sequence, 3u);
    EXPECT_EQ(items[2].value.id, 4);
    EXPECT_EQ(items[2].header.sequence, 4u);
    const auto latest = buffer.latest();
    ASSERT_TRUE(latest.has_value());
    EXPECT_EQ(latest->value.id, 4);
    EXPECT_EQ(latest->value.text, "four");
    EXPECT_EQ(latest->header.sequence, 4u);

    EXPECT_TRUE(buffer.push(Payload{5, "five"}, makeHeader(5.0)));
    EXPECT_EQ(buffer.droppedCount(), 2u);
    EXPECT_EQ(buffer.lastSequence(), 5u);
    const auto after = buffer.snapshot();
    ASSERT_EQ(after.size(), 3u);
    EXPECT_EQ(after[0].value.id, 3);
    EXPECT_EQ(after[1].value.id, 4);
    EXPECT_EQ(after[2].value.id, 5);
    EXPECT_EQ(after[2].header.sequence, 5u);
}

TEST(RingBufferTest, RepeatedOverflowKeepsNewestWindowAndCountsDrops) {
    RingBuffer<int> buffer(4);
    constexpr int kTotal = 100;
    for (int i = 1; i <= kTotal; ++i) {
        EXPECT_TRUE(buffer.push(i, makeHeader(static_cast<double>(i) * 0.25)));
    }
    EXPECT_EQ(buffer.size(), 4u);
    EXPECT_EQ(buffer.droppedCount(), 96u);
    EXPECT_EQ(buffer.lastSequence(), 100u);
    const auto snapshot = buffer.snapshot();
    ASSERT_EQ(snapshot.size(), 4u);
    for (std::size_t i = 0; i < snapshot.size(); ++i) {
        EXPECT_EQ(snapshot[i].value, 97 + static_cast<int>(i));
        EXPECT_EQ(snapshot[i].header.sequence, 97u + i);
    }
    const auto latest = buffer.latest();
    ASSERT_TRUE(latest.has_value());
    EXPECT_EQ(latest->value, 100);
}

TEST(RingBufferTest, SnapshotUsesArrivalOrderNotSampleTime) {
    RingBuffer<int> buffer(4);
    EXPECT_TRUE(buffer.push(10, makeHeader(5.0)));
    EXPECT_TRUE(buffer.push(20, makeHeader(1.0)));
    EXPECT_TRUE(buffer.push(30, makeHeader(3.0)));
    const auto snapshot = buffer.snapshot();
    ASSERT_EQ(snapshot.size(), 3u);
    EXPECT_EQ(snapshot[0].value, 10);
    EXPECT_EQ(snapshot[0].header.sampleTime.nanoseconds(), at(5.0).nanoseconds());
    EXPECT_EQ(snapshot[1].value, 20);
    EXPECT_EQ(snapshot[1].header.sampleTime.nanoseconds(), at(1.0).nanoseconds());
    EXPECT_EQ(snapshot[2].value, 30);
    EXPECT_EQ(snapshot[2].header.sampleTime.nanoseconds(), at(3.0).nanoseconds());
    const auto latest = buffer.latest();
    ASSERT_TRUE(latest.has_value());
    EXPECT_EQ(latest->value, 30);
}

TEST(RingBufferTest, FindNearestUsesSampleTimeWithNewestTieBreak) {
    RingBuffer<int> buffer(8);
    EXPECT_TRUE(buffer.push(10, makeHeader(10.0)));
    EXPECT_TRUE(buffer.push(20, makeHeader(20.0)));
    EXPECT_TRUE(buffer.push(30, makeHeader(30.0)));
    const auto expectNearest = [&](double query, int expected) {
        const auto nearest = buffer.findNearest(at(query));
        ASSERT_TRUE(nearest.has_value()) << "query=" << query;
        EXPECT_EQ(nearest->value, expected) << "query=" << query;
    };
    expectNearest(10.0, 10);
    expectNearest(14.0, 10);
    expectNearest(15.0, 20);  // 10/20 等距，取较新到达者 20
    expectNearest(19.0, 20);
    expectNearest(21.0, 20);
    expectNearest(25.0, 30);  // 20/30 等距，取较新到达者 30
    expectNearest(36.0, 30);
    expectNearest(-100.0, 10);
    expectNearest(100.0, 30);

    // publishTime 不参与最近邻：即使 publishTime 顺序相反，仍按 sampleTime 选择。
    DataHeader early = makeHeader(5.0);
    early.publishTime = at(1000.0);
    DataHeader late = makeHeader(6.0);
    late.publishTime = at(0.0);
    RingBuffer<int> second(4);
    EXPECT_TRUE(second.push(1, early));
    EXPECT_TRUE(second.push(2, late));
    const auto nearestEarly = second.findNearest(at(5.4));
    ASSERT_TRUE(nearestEarly.has_value());
    EXPECT_EQ(nearestEarly->value, 1);
    const auto nearestLate = second.findNearest(at(5.6));
    ASSERT_TRUE(nearestLate.has_value());
    EXPECT_EQ(nearestLate->value, 2);
}

TEST(RingBufferTest, FindNearestTieChoosesNewerArrival) {
    RingBuffer<int> buffer(4);
    EXPECT_TRUE(buffer.push(1, makeHeader(20.0)));  // 较早到达，sampleTime=20
    EXPECT_TRUE(buffer.push(2, makeHeader(10.0)));  // 较新到达，sampleTime=10
    const auto nearest = buffer.findNearest(at(15.0));
    ASSERT_TRUE(nearest.has_value());
    EXPECT_EQ(nearest->value, 2);
    EXPECT_EQ(nearest->header.sampleTime.nanoseconds(), at(10.0).nanoseconds());
}

TEST(RingBufferTest, FindNearestHandlesExtremeTimestampsWithoutOverflow) {
    const RuntimeTime minTime = RuntimeTime::fromNanoseconds(std::numeric_limits<std::int64_t>::min());
    const RuntimeTime maxTime = RuntimeTime::fromNanoseconds(std::numeric_limits<std::int64_t>::max());
    DataHeader minHeader = makeHeader(0.0);
    minHeader.sampleTime = minTime;
    DataHeader maxHeader = makeHeader(0.0);
    maxHeader.sampleTime = maxTime;
    RingBuffer<int> buffer(2);
    EXPECT_TRUE(buffer.push(1, minHeader));
    EXPECT_TRUE(buffer.push(2, maxHeader));
    const auto atZero = buffer.findNearest(RuntimeTime::fromNanoseconds(0));
    ASSERT_TRUE(atZero.has_value());
    EXPECT_EQ(atZero->value, 2);  // |INT64_MAX-0| 比 |INT64_MIN-0| 小 1
    const auto atMax = buffer.findNearest(maxTime);
    ASSERT_TRUE(atMax.has_value());
    EXPECT_EQ(atMax->value, 2);
    const auto atMin = buffer.findNearest(minTime);
    ASSERT_TRUE(atMin.has_value());
    EXPECT_EQ(atMin->value, 1);
    const auto atMinusOne = buffer.findNearest(RuntimeTime::fromNanoseconds(-1));
    ASSERT_TRUE(atMinusOne.has_value());
    EXPECT_EQ(atMinusOne->value, 1);
}

TEST(RingBufferTest, ConcurrentProducerAndSnapshotsStayBoundedAndOrdered) {
    RingBuffer<int> buffer(8);
    constexpr int kTotal = 5000;
    std::atomic<bool> producerDone{false};
    std::atomic<bool> consumerStarted{false};
    std::atomic<int> errors{0};
    std::atomic<int> snapshots{0};
    std::thread consumer([&] {
        while (!producerDone.load(std::memory_order_acquire)) {
            const auto snapshot = buffer.snapshot();
            if (snapshot.size() > 8u) {
                errors.fetch_add(1, std::memory_order_relaxed);
            }
            std::uint64_t previous = 0;
            for (const auto& item : snapshot) {
                if (item.value != static_cast<int>(item.header.sequence) ||
                    item.header.sequence <= previous) {
                    errors.fetch_add(1, std::memory_order_relaxed);
                }
                previous = item.header.sequence;
            }
            const auto latest = buffer.latest();
            if (latest.has_value() && latest->header.sequence > static_cast<std::uint64_t>(kTotal)) {
                errors.fetch_add(1, std::memory_order_relaxed);
            }
            const auto nearest = buffer.findNearest(
                RuntimeTime::fromNanoseconds(static_cast<std::int64_t>(previous) + 1));
            if (nearest.has_value() && nearest->header.sequence > static_cast<std::uint64_t>(kTotal)) {
                errors.fetch_add(1, std::memory_order_relaxed);
            }
            if (buffer.size() > 8u) {
                errors.fetch_add(1, std::memory_order_relaxed);
            }
            snapshots.fetch_add(1, std::memory_order_relaxed);
            consumerStarted.store(true, std::memory_order_release);
        }
    });
    waitUntilTrue(consumerStarted);
    std::thread producer([&] {
        for (int i = 1; i <= kTotal; ++i) {
            DataHeader header = makeHeader(0.0);
            header.sampleTime = RuntimeTime::fromNanoseconds(static_cast<std::int64_t>(i));
            buffer.push(i, header);
        }
        producerDone.store(true, std::memory_order_release);
    });
    producer.join();
    consumer.join();
    EXPECT_EQ(errors.load(), 0);
    EXPECT_GT(snapshots.load(), 0);
    EXPECT_EQ(buffer.size(), 8u);
    EXPECT_EQ(buffer.droppedCount(), static_cast<std::uint64_t>(kTotal - 8));
    EXPECT_EQ(buffer.lastSequence(), static_cast<std::uint64_t>(kTotal));
    const auto finalSnapshot = buffer.snapshot();
    ASSERT_EQ(finalSnapshot.size(), 8u);
    for (std::size_t i = 0; i < finalSnapshot.size(); ++i) {
        const int expected = kTotal - 7 + static_cast<int>(i);
        EXPECT_EQ(finalSnapshot[i].value, expected);
        EXPECT_EQ(finalSnapshot[i].header.sequence, static_cast<std::uint64_t>(expected));
    }
    const auto latest = buffer.latest();
    ASSERT_TRUE(latest.has_value());
    EXPECT_EQ(latest->value, kTotal);
}

TEST(RingBufferTest, ConcurrentProducersGetUniqueIncreasingSequences) {
    constexpr int kProducers = 2;
    constexpr int kPerProducer = 1000;
    constexpr int kTotal = kProducers * kPerProducer;
    RingBuffer<int> buffer(kTotal);
    std::atomic<int> ready{0};
    std::atomic<bool> start{false};
    std::vector<std::thread> producers;
    producers.reserve(kProducers);
    for (int p = 0; p < kProducers; ++p) {
        producers.emplace_back([&, p] {
            ready.fetch_add(1, std::memory_order_release);
            while (!start.load(std::memory_order_acquire)) {
                std::this_thread::yield();
            }
            for (int i = 0; i < kPerProducer; ++i) {
                buffer.push(p * kPerProducer + i + 1, makeHeader(0.0));
            }
        });
    }
    while (ready.load(std::memory_order_acquire) < kProducers) {
        std::this_thread::yield();
    }
    start.store(true, std::memory_order_release);
    for (auto& producer : producers) {
        producer.join();
    }
    EXPECT_EQ(buffer.droppedCount(), 0u);
    EXPECT_EQ(buffer.size(), static_cast<std::size_t>(kTotal));
    EXPECT_EQ(buffer.lastSequence(), static_cast<std::uint64_t>(kTotal));
    const auto snapshot = buffer.snapshot();
    ASSERT_EQ(snapshot.size(), static_cast<std::size_t>(kTotal));
    std::vector<bool> seen(static_cast<std::size_t>(kTotal) + 1, false);
    for (std::size_t i = 0; i < snapshot.size(); ++i) {
        EXPECT_EQ(snapshot[i].header.sequence, static_cast<std::uint64_t>(i + 1));
        ASSERT_GE(snapshot[i].value, 1);
        ASSERT_LE(snapshot[i].value, kTotal);
        const auto index = static_cast<std::size_t>(snapshot[i].value);
        EXPECT_FALSE(seen[index]);
        seen[index] = true;
    }
}

// ---------------------------------------------------------------------------
// EventQueue<T>
// ---------------------------------------------------------------------------

TEST(EventQueueTest, RejectsZeroCapacityAndReportsDefaults) {
    EXPECT_THROW(EventQueue<int>{0}, std::invalid_argument);
    EventQueue<int> queue(3);
    EXPECT_EQ(queue.capacity(), 3u);
    EXPECT_EQ(queue.size(), 0u);
    EXPECT_EQ(queue.droppedCount(), 0u);
    EXPECT_FALSE(queue.closed());
    EXPECT_EQ(queue.policy(), OverflowPolicy::DropOldest);
    EXPECT_EQ(queue.acceptedCount(), 0u);
    EXPECT_EQ(queue.lastSequence(), 0u);
    // OverflowPolicy 既可命名空间限定，也可通过 EventQueue<T>::OverflowPolicy / Policy 使用。
    EXPECT_EQ(EventQueue<int>::OverflowPolicy::DropOldest, OverflowPolicy::DropOldest);
    EXPECT_EQ(EventQueue<int>::Policy::RejectNewest, OverflowPolicy::RejectNewest);
    EXPECT_FALSE(queue.tryPop().has_value());
    Sample<int> out;
    EXPECT_FALSE(queue.tryPop(out));
    EXPECT_FALSE(queue.popFor(ZERO_DURATION).has_value());
    EXPECT_FALSE(queue.popFor(milliseconds(-10)).has_value());
    EXPECT_TRUE(queue.popBatch(4).empty());
    EXPECT_TRUE(queue.popBatch(0).empty());
}

TEST(EventQueueTest, PushAssignsSequenceAndPreservesProducerHeader) {
    EventQueue<int> queue(4);
    DataHeader header = makeHeader(1.0, 5);
    header.publishTime = at(1.25);
    header.sequence = 123;
    EXPECT_TRUE(queue.push(7, header));
    EXPECT_EQ(header.sequence, 123u);  // 调用者 header 不被修改
    Sample<int> out;
    EXPECT_TRUE(queue.tryPop(out));
    EXPECT_EQ(out.value, 7);
    EXPECT_EQ(out.header.sequence, 1u);
    EXPECT_EQ(out.header.sampleTime.nanoseconds(), at(1.0).nanoseconds());
    EXPECT_EQ(out.header.publishTime.nanoseconds(), at(1.25).nanoseconds());
    EXPECT_EQ(out.header.sourceId, 5u);
    EXPECT_EQ(out.header.epoch, 3u);
    EXPECT_EQ(out.header.sessionId, 11u);
    EXPECT_TRUE(out.header.valid);
    EXPECT_EQ(queue.acceptedCount(), 1u);
    EXPECT_EQ(queue.lastSequence(), 1u);
}

TEST(EventQueueTest, DropOldestAcceptsNewAndEvictsOldest) {
    EventQueue<int> queue(3, OverflowPolicy::DropOldest);
    EXPECT_EQ(queue.policy(), OverflowPolicy::DropOldest);
    EXPECT_TRUE(queue.push(1, makeHeader(1.0)));
    EXPECT_TRUE(queue.push(2, makeHeader(2.0)));
    EXPECT_TRUE(queue.push(3, makeHeader(3.0)));
    EXPECT_EQ(queue.size(), 3u);
    EXPECT_EQ(queue.droppedCount(), 0u);
    EXPECT_TRUE(queue.push(4, makeHeader(4.0)));  // 丢 1
    EXPECT_EQ(queue.size(), 3u);
    EXPECT_EQ(queue.droppedCount(), 1u);
    EXPECT_EQ(queue.acceptedCount(), 4u);
    EXPECT_EQ(queue.lastSequence(), 4u);
    const auto batch = queue.popBatch(10);
    ASSERT_EQ(batch.size(), 3u);
    EXPECT_EQ(batch[0].value, 2);
    EXPECT_EQ(batch[0].header.sequence, 2u);
    EXPECT_EQ(batch[1].value, 3);
    EXPECT_EQ(batch[1].header.sequence, 3u);
    EXPECT_EQ(batch[2].value, 4);
    EXPECT_EQ(batch[2].header.sequence, 4u);
    EXPECT_EQ(queue.size(), 0u);

    // 排空后继续 push：sequence 续接。
    DataHeader next = makeHeader(5.0, 6);
    next.publishTime = at(5.25);
    EXPECT_TRUE(queue.push(5, next));
    const auto popped = queue.tryPop();
    ASSERT_TRUE(popped.has_value());
    EXPECT_EQ(popped->value, 5);
    EXPECT_EQ(popped->header.sequence, 5u);
    EXPECT_EQ(popped->header.publishTime.nanoseconds(), at(5.25).nanoseconds());
    EXPECT_EQ(popped->header.sourceId, 6u);
    EXPECT_EQ(popped->header.epoch, 3u);
    EXPECT_TRUE(popped->header.valid);
}

TEST(EventQueueTest, RejectNewestKeepsQueuedEventsAndCountsRejections) {
    EventQueue<int> queue(3, OverflowPolicy::RejectNewest);
    EXPECT_EQ(queue.policy(), OverflowPolicy::RejectNewest);
    EXPECT_TRUE(queue.push(1, makeHeader(1.0)));
    EXPECT_TRUE(queue.push(2, makeHeader(2.0)));
    EXPECT_TRUE(queue.push(3, makeHeader(3.0)));
    EXPECT_FALSE(queue.push(4, makeHeader(4.0)));
    EXPECT_FALSE(queue.push(5, makeHeader(5.0)));
    EXPECT_EQ(queue.size(), 3u);
    EXPECT_EQ(queue.droppedCount(), 2u);
    EXPECT_EQ(queue.acceptedCount(), 3u);
    EXPECT_EQ(queue.lastSequence(), 3u);

    // 被拒绝的事件不消耗 sequence；下一条被接受的事件为 4。
    const auto first = queue.popFor(ZERO_DURATION);
    ASSERT_TRUE(first.has_value());
    EXPECT_EQ(first->value, 1);
    EXPECT_EQ(first->header.sequence, 1u);
    EXPECT_TRUE(queue.push(6, makeHeader(6.0)));
    EXPECT_EQ(queue.lastSequence(), 4u);
    EXPECT_EQ(queue.acceptedCount(), 4u);
    const auto batch = queue.popBatch(10);
    ASSERT_EQ(batch.size(), 3u);
    EXPECT_EQ(batch[0].value, 2);
    EXPECT_EQ(batch[0].header.sequence, 2u);
    EXPECT_EQ(batch[1].value, 3);
    EXPECT_EQ(batch[1].header.sequence, 3u);
    EXPECT_EQ(batch[2].value, 6);
    EXPECT_EQ(batch[2].header.sequence, 4u);
    EXPECT_EQ(queue.size(), 0u);
    EXPECT_EQ(queue.droppedCount(), 2u);
}

TEST(EventQueueTest, PopBatchReturnsFifoUpToMax) {
    EventQueue<int> queue(8);
    for (int i = 10; i <= 16; ++i) {
        EXPECT_TRUE(queue.push(i, makeHeader(static_cast<double>(i) * 0.25)));
    }
    EXPECT_TRUE(queue.popBatch(0).empty());
    const auto first = queue.popBatch(3);
    ASSERT_EQ(first.size(), 3u);
    EXPECT_EQ(first[0].value, 10);
    EXPECT_EQ(first[0].header.sequence, 1u);
    EXPECT_EQ(first[1].value, 11);
    EXPECT_EQ(first[1].header.sequence, 2u);
    EXPECT_EQ(first[2].value, 12);
    EXPECT_EQ(first[2].header.sequence, 3u);
    EXPECT_EQ(queue.size(), 4u);
    const auto rest = queue.popBatch(100);
    ASSERT_EQ(rest.size(), 4u);
    EXPECT_EQ(rest[0].value, 13);
    EXPECT_EQ(rest[1].value, 14);
    EXPECT_EQ(rest[2].value, 15);
    EXPECT_EQ(rest[3].value, 16);
    EXPECT_EQ(rest[3].header.sequence, 7u);
    EXPECT_TRUE(queue.popBatch(1).empty());
    EXPECT_EQ(queue.size(), 0u);
    EXPECT_TRUE(queue.push(17, makeHeader(4.25)));
    const auto all = queue.popBatch();  // 缺省 maxCount 弹出当前全部
    ASSERT_EQ(all.size(), 1u);
    EXPECT_EQ(all[0].value, 17);
    EXPECT_EQ(all[0].header.sequence, 8u);
}

TEST(EventQueueTest, CloseRejectsNewPushesAndDrainsQueuedEvents) {
    EventQueue<int> queue(3);
    EXPECT_TRUE(queue.push(1, makeHeader(1.0)));
    EXPECT_TRUE(queue.push(2, makeHeader(2.0)));
    queue.close();
    EXPECT_TRUE(queue.closed());
    queue.close();  // 幂等
    EXPECT_TRUE(queue.closed());
    EXPECT_FALSE(queue.push(3, makeHeader(3.0)));
    EXPECT_EQ(queue.droppedCount(), 1u);
    EXPECT_EQ(queue.size(), 2u);
    EXPECT_EQ(queue.acceptedCount(), 2u);
    EXPECT_EQ(queue.lastSequence(), 2u);

    // 关闭后已排队事件仍可按 FIFO 排空。
    Sample<int> out;
    EXPECT_TRUE(queue.pop(out));
    EXPECT_EQ(out.value, 1);
    EXPECT_EQ(out.header.sequence, 1u);
    const auto second = queue.popFor(seconds(1.0));
    ASSERT_TRUE(second.has_value());
    EXPECT_EQ(second->value, 2);
    EXPECT_EQ(second->header.sequence, 2u);

    // 关闭且为空后所有弹出路径立即给出“无事件”。
    EXPECT_FALSE(queue.tryPop(out));
    EXPECT_FALSE(queue.tryPop().has_value());
    EXPECT_FALSE(queue.pop(out));
    EXPECT_FALSE(queue.pop().has_value());
    EXPECT_FALSE(queue.popFor(seconds(5.0)).has_value());
    EXPECT_TRUE(queue.popBatch(2).empty());
    EXPECT_EQ(queue.size(), 0u);

    EXPECT_FALSE(queue.push(4, makeHeader(4.0)));
    EXPECT_EQ(queue.droppedCount(), 2u);
    EXPECT_EQ(queue.acceptedCount(), 2u);
    EXPECT_EQ(queue.lastSequence(), 2u);
}

TEST(EventQueueTest, CloseWakesBlockingPopWhenEmpty) {
    EventQueue<int> queue(2);
    std::atomic<bool> ready{false};
    bool popped = true;
    std::thread waiter([&] {
        ready.store(true, std::memory_order_release);
        Sample<int> out;
        popped = queue.pop(out);
    });
    waitUntilTrue(ready);
    for (int i = 0; i < 50; ++i) {
        std::this_thread::yield();
    }
    const auto start = std::chrono::steady_clock::now();
    queue.close();
    waiter.join();
    const auto elapsed = elapsedMs(std::chrono::steady_clock::now() - start);
    EXPECT_FALSE(popped);
    EXPECT_LT(elapsed, 5000);
}

TEST(EventQueueTest, CloseWakesBlockedPopForWithoutWaitingForTimeout) {
    EventQueue<int> queue(2);
    std::atomic<bool> ready{false};
    std::optional<Sample<int>> result;
    std::thread waiter([&] {
        ready.store(true, std::memory_order_release);
        result = queue.popFor(seconds(10.0));
    });
    waitUntilTrue(ready);
    for (int i = 0; i < 50; ++i) {
        std::this_thread::yield();
    }
    const auto start = std::chrono::steady_clock::now();
    queue.close();
    waiter.join();
    const auto elapsed = elapsedMs(std::chrono::steady_clock::now() - start);
    EXPECT_FALSE(result.has_value());
    EXPECT_LT(elapsed, 5000);
}

TEST(EventQueueTest, BlockingPopDrainsQueuedItemThenCloseReturnsFalse) {
    EventQueue<int> queue(2);
    std::atomic<bool> ready{false};
    bool popped = false;
    int value = 0;
    std::thread waiter([&] {
        ready.store(true, std::memory_order_release);
        Sample<int> out;
        popped = queue.pop(out);
        value = out.value;
    });
    waitUntilTrue(ready);
    for (int i = 0; i < 50; ++i) {
        std::this_thread::yield();
    }
    EXPECT_TRUE(queue.push(42, makeHeader(4.25)));
    queue.close();
    waiter.join();
    EXPECT_TRUE(popped);
    EXPECT_EQ(value, 42);
    Sample<int> leftover;
    EXPECT_FALSE(queue.pop(leftover));
}

TEST(EventQueueTest, PopForReturnsNulloptOnTimeout) {
    EventQueue<int> queue(2);
    const auto start = std::chrono::steady_clock::now();
    const auto result = queue.popFor(milliseconds(40));
    const auto elapsed = elapsedMs(std::chrono::steady_clock::now() - start);
    EXPECT_FALSE(result.has_value());
    EXPECT_GE(elapsed, 20);
    EXPECT_LT(elapsed, 5000);
}

TEST(EventQueueTest, PopForWakesWhenProducerPushes) {
    EventQueue<int> queue(2);
    std::atomic<bool> ready{false};
    std::optional<Sample<int>> result;
    std::thread waiter([&] {
        ready.store(true, std::memory_order_release);
        result = queue.popFor(seconds(5.0));
    });
    waitUntilTrue(ready);
    for (int i = 0; i < 50; ++i) {
        std::this_thread::yield();
    }
    EXPECT_TRUE(queue.push(123, makeHeader(1.25)));
    waiter.join();
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->value, 123);
    EXPECT_EQ(result->header.sequence, 1u);
}

TEST(EventQueueTest, SupportsMoveOnlyPayloads) {
    EventQueue<std::unique_ptr<int>> queue(2);
    EXPECT_TRUE(queue.push(std::make_unique<int>(11), makeHeader(1.0)));
    const auto popped = queue.tryPop();
    ASSERT_TRUE(popped.has_value());
    ASSERT_NE(popped->value, nullptr);
    EXPECT_EQ(*popped->value, 11);
    EXPECT_EQ(popped->header.sequence, 1u);

    EXPECT_TRUE(queue.push(std::make_unique<int>(12), makeHeader(2.0)));
    Sample<std::unique_ptr<int>> out;
    EXPECT_TRUE(queue.pop(out));
    ASSERT_NE(out.value, nullptr);
    EXPECT_EQ(*out.value, 12);
    EXPECT_EQ(out.header.sequence, 2u);

    EXPECT_TRUE(queue.push(std::make_unique<int>(13), makeHeader(3.0)));
    auto batch = queue.popBatch();
    ASSERT_EQ(batch.size(), 1u);
    ASSERT_NE(batch[0].value, nullptr);
    EXPECT_EQ(*batch[0].value, 13);
    EXPECT_EQ(batch[0].header.sequence, 3u);
}

TEST(EventQueueTest, ConcurrentProducerConsumerDropOldestPreservesOrderAndAccounting) {
    constexpr int kTotal = 5000;
    EventQueue<int> queue(64, OverflowPolicy::DropOldest);
    std::atomic<bool> ready{false};
    std::vector<int> received;
    std::vector<std::uint64_t> sequences;
    received.reserve(kTotal);
    sequences.reserve(kTotal);
    std::thread consumer([&] {
        ready.store(true, std::memory_order_release);
        Sample<int> out;
        while (queue.pop(out)) {
            received.push_back(out.value);
            sequences.push_back(out.header.sequence);
        }
    });
    waitUntilTrue(ready);
    for (int i = 0; i < 50; ++i) {
        std::this_thread::yield();
    }
    DataHeader header = makeHeader(0.0);
    for (int i = 1; i <= kTotal; ++i) {
        header.sampleTime = RuntimeTime::fromNanoseconds(static_cast<std::int64_t>(i));
        EXPECT_TRUE(queue.push(i, header));
    }
    queue.close();
    consumer.join();
    ASSERT_EQ(received.size(), sequences.size());
    EXPECT_GT(received.size(), 0u);
    std::uint64_t previousSequence = 0;
    int previousValue = 0;
    for (std::size_t i = 0; i < received.size(); ++i) {
        EXPECT_EQ(received[i], static_cast<int>(sequences[i]));
        EXPECT_GT(received[i], previousValue);
        EXPECT_GT(sequences[i], previousSequence);
        previousSequence = sequences[i];
        previousValue = received[i];
    }
    EXPECT_EQ(queue.size(), 0u);
    EXPECT_TRUE(queue.closed());
    EXPECT_EQ(queue.acceptedCount(), static_cast<std::uint64_t>(kTotal));
    EXPECT_EQ(queue.lastSequence(), static_cast<std::uint64_t>(kTotal));
    EXPECT_EQ(static_cast<std::size_t>(queue.droppedCount()) + received.size(),
              static_cast<std::size_t>(kTotal));
}

TEST(EventQueueTest, ConcurrentProducerConsumerRejectNewestKeepsFifoAndContiguousSequence) {
    constexpr int kTotal = 5000;
    EventQueue<int> queue(32, OverflowPolicy::RejectNewest);
    std::atomic<bool> ready{false};
    std::vector<int> acceptedValues;
    acceptedValues.reserve(kTotal);
    std::vector<int> received;
    std::vector<std::uint64_t> sequences;
    received.reserve(kTotal);
    sequences.reserve(kTotal);
    std::thread consumer([&] {
        ready.store(true, std::memory_order_release);
        Sample<int> out;
        while (queue.pop(out)) {
            received.push_back(out.value);
            sequences.push_back(out.header.sequence);
        }
    });
    waitUntilTrue(ready);
    for (int i = 0; i < 50; ++i) {
        std::this_thread::yield();
    }
    DataHeader header = makeHeader(0.0);
    for (int i = 1; i <= kTotal; ++i) {
        header.sampleTime = RuntimeTime::fromNanoseconds(static_cast<std::int64_t>(i));
        if (queue.push(i, header)) {
            acceptedValues.push_back(i);
        }
    }
    const std::size_t accepted = acceptedValues.size();
    queue.close();
    consumer.join();
    EXPECT_GT(accepted, 0u);
    EXPECT_EQ(received, acceptedValues);
    ASSERT_EQ(sequences.size(), accepted);
    for (std::size_t i = 0; i < sequences.size(); ++i) {
        EXPECT_EQ(sequences[i], static_cast<std::uint64_t>(i + 1));
    }
    EXPECT_EQ(queue.size(), 0u);
    EXPECT_TRUE(queue.closed());
    EXPECT_EQ(queue.acceptedCount(), static_cast<std::uint64_t>(accepted));
    EXPECT_EQ(queue.lastSequence(), static_cast<std::uint64_t>(accepted));
    EXPECT_EQ(queue.droppedCount(), static_cast<std::uint64_t>(kTotal - static_cast<int>(accepted)));
}

TEST(EventQueueTest, MultiProducerSingleConsumerPreservesSequenceOrder) {
    constexpr int kProducers = 2;
    constexpr int kPerProducer = 1000;
    constexpr int kTotal = kProducers * kPerProducer;
    EventQueue<int> queue(kTotal, OverflowPolicy::RejectNewest);
    std::atomic<int> ready{0};
    std::atomic<bool> start{false};
    std::atomic<bool> consumerReady{false};
    std::atomic<int> pushFailures{0};
    std::vector<std::uint64_t> sequences;
    std::vector<int> values;
    sequences.reserve(kTotal);
    values.reserve(kTotal);
    std::thread consumer([&] {
        consumerReady.store(true, std::memory_order_release);
        Sample<int> out;
        while (queue.pop(out)) {
            sequences.push_back(out.header.sequence);
            values.push_back(out.value);
        }
    });
    waitUntilTrue(consumerReady);
    std::vector<std::thread> producers;
    producers.reserve(kProducers);
    for (int p = 0; p < kProducers; ++p) {
        producers.emplace_back([&, p] {
            ready.fetch_add(1, std::memory_order_release);
            while (!start.load(std::memory_order_acquire)) {
                std::this_thread::yield();
            }
            for (int i = 0; i < kPerProducer; ++i) {
                if (!queue.push(p * kPerProducer + i + 1, makeHeader(0.0))) {
                    pushFailures.fetch_add(1, std::memory_order_relaxed);
                }
            }
        });
    }
    while (ready.load(std::memory_order_acquire) < kProducers) {
        std::this_thread::yield();
    }
    start.store(true, std::memory_order_release);
    for (auto& producer : producers) {
        producer.join();
    }
    queue.close();
    consumer.join();
    EXPECT_EQ(pushFailures.load(), 0);
    EXPECT_EQ(sequences.size(), static_cast<std::size_t>(kTotal));
    EXPECT_EQ(values.size(), static_cast<std::size_t>(kTotal));
    ASSERT_EQ(sequences.size(), values.size());
    std::vector<bool> seen(static_cast<std::size_t>(kTotal) + 1, false);
    for (std::size_t i = 0; i < sequences.size(); ++i) {
        EXPECT_EQ(sequences[i], static_cast<std::uint64_t>(i + 1));
        ASSERT_GE(values[i], 1);
        ASSERT_LE(values[i], kTotal);
        const auto index = static_cast<std::size_t>(values[i]);
        EXPECT_FALSE(seen[index]);
        seen[index] = true;
    }
    EXPECT_EQ(queue.droppedCount(), 0u);
    EXPECT_EQ(queue.size(), 0u);
    EXPECT_TRUE(queue.closed());
}

}  // namespace boomBirds
