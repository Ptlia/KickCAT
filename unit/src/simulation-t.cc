#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include <memory>
#include <string>
#include <vector>

#include "mocks/Time.h"

#include "kickcat/Bus.h"
#include "kickcat/Link.h"
#include "kickcat/LoopbackSocket.h"
#include "kickcat/OS/Filesystem.h"
#include "kickcat/SocketNull.h"
#include "kickcat/simulation/SimulatedSlave.h"
#include "kickcat/simulation/Topology.h"

using namespace kickcat;
using namespace kickcat::sim;
using json = nlohmann::json;

TEST(ParseTopology, empty_object_is_empty_plan)
{
    TopologyPlan plan = parseTopology(json::object(), 4);
    EXPECT_FALSE(plan.injection.has_value());
    EXPECT_TRUE(plan.links.empty());
    EXPECT_FALSE(plan.redundancy_injection.has_value());
}

TEST(ParseTopology, parses_injection_links_redundancy)
{
    json topo = {
        {"injection", {{"node", 0}, {"port", 0}}},
        {"links", json::array({
            {{"a", 0}, {"port_a", 1}, {"b", 1}, {"port_b", 0}},
            {{"a", 0}, {"port_a", 3}, {"b", 2}, {"port_b", 0}},
        })},
        {"redundancy_injection", {{"node", 2}, {"port", 1}}},
    };
    TopologyPlan plan = parseTopology(topo, 3);

    ASSERT_TRUE(plan.injection.has_value());
    EXPECT_EQ(plan.injection->node, 0);
    ASSERT_EQ(plan.links.size(), 2u);
    EXPECT_EQ(plan.links[1].a, 0);
    EXPECT_EQ(plan.links[1].port_a, 3);
    EXPECT_EQ(plan.links[1].b, 2);
    ASSERT_TRUE(plan.redundancy_injection.has_value());
    EXPECT_EQ(plan.redundancy_injection->node, 2);
}

TEST(ParseTopology, rejects_out_of_range_node)
{
    json topo = {{"links", json::array({{{"a", 0}, {"port_a", 1}, {"b", 5}, {"port_b", 0}}})}};
    EXPECT_THROW(parseTopology(topo, 3), std::runtime_error);  // node 5 >= count 3
}

TEST(ParseTopology, rejects_out_of_range_port)
{
    json topo = {{"injection", {{"node", 0}, {"port", 9}}}};
    EXPECT_THROW(parseTopology(topo, 3), std::runtime_error);  // port 9 >= PORT_COUNT
}

namespace
{
    // A slave built from kickcat_esi_test_basic.xml plus extra config keys, read by a real master.
    class SimulatedSlaveOptionsTest : public testing::Test
    {
    protected:
        static constexpr char const* CONFIG = "sim_options_test.json";

        void TearDown() override
        {
            resetMockClock();
            bus_.reset();
            link_.reset();
            loopback_.reset();
            sim_.reset();
            EXPECT_TRUE(filesystem::removeFile(CONFIG));
        }

        void start(std::string const& extra_params)
        {
            resetMockClock();
            ASSERT_TRUE(filesystem::writeFile(CONFIG, "{\"esi\": \"kickcat_esi_test_basic.xml\"" + extra_params + "}"));

            sim_ = std::make_unique<SimulatedSlave>(buildSlave(CONFIG));
            sim_->slave->start();

            loopback_ = std::make_shared<LoopbackSocket>(std::vector<EmulatedESC*>{sim_->esc.get()},
                                                         [this]() { sim_->slave->routine(); });
            link_ = std::make_shared<Link>(loopback_, std::make_shared<SocketNull>(), [](){});
            bus_  = std::make_unique<Bus>(link_);
            bus_->init(100ms);
            ASSERT_EQ(1u, bus_->slaves().size());
        }

        // System time difference (0x92C) once the master distributes a time one second ahead.
        uint32_t diffAfterTimeOneSecondAhead()
        {
            uint64_t received = static_cast<uint64_t>(sim_->esc->localSystemTime().count()) + 1'000'000'000ull;
            DatagramHeader header{Command::BWR, 0, createAddress(0, reg::DC_SYSTEM_TIME), sizeof(received), 0, 0, 0, 0};
            uint16_t wkc = 0;
            sim_->esc->processDatagram(&header, &received, &wkc);

            uint32_t raw = 0;
            sim_->esc->read(reg::DC_SYSTEM_TIME_DIFF, &raw, sizeof(raw));
            return raw;
        }

        uint16_t aliasRegister()
        {
            uint16_t alias = 0;
            sim_->esc->read(reg::STATION_ALIAS, &alias, sizeof(alias));
            return alias;
        }

        std::unique_ptr<SimulatedSlave> sim_;
        std::shared_ptr<LoopbackSocket> loopback_;
        std::shared_ptr<Link> link_;
        std::unique_ptr<Bus> bus_;
    };
}

TEST_F(SimulatedSlaveOptionsTest, defaults)
{
    start("");

    auto const& sii = bus_->slaves().at(0).sii;
    EXPECT_EQ(0u, sii.info.station_alias);
    EXPECT_EQ(0u, aliasRegister());
    EXPECT_EQ("KickCAT ESI Test Basic", sii.getString(1));
    EXPECT_NE(0u, diffAfterTimeOneSecondAhead() & 0x7FFFFFFF);
}

TEST_F(SimulatedSlaveOptionsTest, real_master_options)
{
    start(", \"station_alias\": 4660, \"sii_order_code_first\": true, \"dc_always_locked\": true");

    auto const& sii = bus_->slaves().at(0).sii;
    EXPECT_EQ(0x1234u, sii.info.station_alias);
    EXPECT_EQ(eeprom::computeInfoCRC(sii.info), sii.info.crc);
    EXPECT_EQ(0x1234u, aliasRegister());
    EXPECT_EQ("kickcat_esi_test_basic", sii.getString(1));
    EXPECT_EQ("KickCAT ESI Test Basic", sii.getString(sii.general.device_name_id));
    EXPECT_EQ(0u, diffAfterTimeOneSecondAhead());
}
