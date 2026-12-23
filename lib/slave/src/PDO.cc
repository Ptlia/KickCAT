#include <algorithm>

#include "kickcat/PDO.h"
#include "kickcat/debug.h"
#include "kickcat/CoE/protocol.h"
#include "protocol.h"


namespace kickcat
{
    std::vector<SyncManagerConfig> PDO::collectSms(SmRegisters const& registers, uint8_t direction)
    {
        // The first configured buffered SM of the direction, followed by the SMs of the same direction
        // that extend it contiguously (e.g. one SM per process data byte).
        std::vector<SyncManagerConfig> sms;
        for (uint8_t i = 0; i < reg::SYNC_MANAGER_MAX; i++)
        {
            auto const& sync = registers[i];

            // An empty SM has control 0, which would match a buffered input.
            if (sync.length == 0)
            {
                continue;
            }
            if ((sync.control & 0x0F) != (SM_CONTROL_MODE_BUFFERED | direction))
            {
                continue;
            }
            if (not sms.empty())
            {
                auto const& last = sms.back();
                if (sync.start_address != (last.start_address + last.length))
                {
                    continue;
                }
            }

            if (direction == SM_CONTROL_DIRECTION_WRITE)
            {
                sms.push_back(SYNC_MANAGER_PI_OUT(i, sync.start_address, sync.length));
            }
            else
            {
                sms.push_back(SYNC_MANAGER_PI_IN(i, sync.start_address, sync.length));
            }
        }
        return sms;
    }

    int32_t PDO::configure()
    {
        // A slave can lack either process data direction.
        sm_input_  = SyncManagerConfig{0, 0, 0, 0, SyncManager::Unused};
        sm_output_ = SyncManagerConfig{0, 0, 0, 0, SyncManager::Unused};

        // sm_input_/sm_output_ describe the whole contiguous range, as seen through the FMMU.
        auto merge = [](std::vector<SyncManagerConfig> const& sms, SyncManagerConfig& out)
        {
            if (sms.empty())
            {
                return;
            }
            out = sms.front();
            out.length = static_cast<uint16_t>(sms.back().start_address + sms.back().length - out.start_address);
        };

        SmRegisters registers{};
        for (uint8_t i = 0; i < reg::SYNC_MANAGER_MAX; i++)
        {
            esc_->read(reg::SYNC_MANAGER + sizeof(SyncManager::Register) * i, &registers[i], sizeof(SyncManager::Register));
        }

        sm_inputs_  = collectSms(registers, SM_CONTROL_DIRECTION_READ);
        sm_outputs_ = collectSms(registers, SM_CONTROL_DIRECTION_WRITE);
        merge(sm_inputs_,  sm_input_);
        merge(sm_outputs_, sm_output_);

        return 0;
    }

    StatusCode PDO::isConfigOk()
    {
        for (auto const& sm : sm_inputs_)
        {
            if (not esc_->isSmValid(sm))
            {
                return StatusCode::INVALID_INPUT_CONFIGURATION;
            }
        }
        for (auto const& sm : sm_outputs_)
        {
            if (not esc_->isSmValid(sm))
            {
                return StatusCode::INVALID_OUTPUT_CONFIGURATION;
            }
        }

        return StatusCode::ECAT_NO_ERROR;
    }

    void PDO::activateOutput(bool is_activated)
    {
        if (not sm_outputs_.empty())
        {
            esc_->setSmActivate(sm_outputs_, is_activated);
        }
    }

    void PDO::activateInput(bool is_activated)
    {
        if (not sm_inputs_.empty())
        {
            esc_->setSmActivate(sm_inputs_, is_activated);
        }
    }

    void PDO::setInput(void* buffer, uint32_t size)
    {
        input_ = buffer;
        input_size_ = size;
    }

    void PDO::setOutput(void* buffer, uint32_t size)
    {
        output_ = buffer;
        output_size_ = size;
    }

    void PDO::updateInput()
    {
        if (input_ == nullptr or sm_input_.type == SyncManager::Unused)
        {
            return;
        }

        int32_t written = esc_->write(sm_input_.start_address, input_, sm_input_.length);

        if (written != sm_input_.length)
        {
            slave_error("PDO::updateInput write error\n");
        }
    }

    void PDO::updateOutput()
    {
        if (output_ == nullptr or sm_output_.type == SyncManager::Unused)
        {
            return;
        }

        int32_t read = esc_->read(sm_output_.start_address, output_, sm_output_.length);

        if (read != sm_output_.length)
        {
            slave_error("PDO::updateOutput read error\n");
            return;
        }
    }

    bool PDO::isAssigned(CoE::Dictionary& dict, uint16_t assign_idx)
    {
        auto [obj, entry] = CoE::findObject(dict, assign_idx, 0);
        return entry != nullptr;
    }

    std::vector<uint16_t> PDO::parseAssignment(CoE::Dictionary& dict, uint16_t assign_idx)
    {
        std::vector<uint16_t> pdo_indices;

        auto [obj0, entry0] = CoE::findObject(dict, assign_idx, 0);
        if (entry0)
        {
            uint8_t count = *static_cast<uint8_t*>(entry0->data);

            for (uint8_t i = 1; i <= count; ++i)
            {
                auto [obj, entry] = CoE::findObject(dict, assign_idx, i);
                if (entry)
                {
                    pdo_indices.push_back(*static_cast<uint16_t*>(entry->data));
                }
            }
        }

        return pdo_indices;
    }

    bool PDO::parsePdoMap(CoE::Dictionary& dict, uint16_t pdo_idx, uint16_t& bit_offset, uint32_t max_size, std::vector<MappedEntry>& out)
    {
        auto [obj0, entry0] = CoE::findObject(dict, pdo_idx, 0);
        if (not entry0)
        {
            return false;
        }

        uint8_t count = *static_cast<uint8_t*>(entry0->data);

        for (uint8_t i = 1; i <= count; ++i)
        {
            auto [obj, entry] = CoE::findObject(dict, pdo_idx, i);
            if (not entry)
            {
                return false;
            }

            uint32_t mapping = *static_cast<uint32_t*>(entry->data);

            uint16_t index = static_cast<uint16_t>((mapping & CoE::PDO::MAPPING_INDEX_MASK) >> CoE::PDO::MAPPING_INDEX_SHIFT);
            uint8_t  sub   = static_cast<uint8_t>((mapping & CoE::PDO::MAPPING_SUB_MASK) >> CoE::PDO::MAPPING_SUB_SHIFT);
            uint8_t  bits  = static_cast<uint8_t>(mapping & CoE::PDO::MAPPING_LENGTH_MASK);

            if (max_size > 0 and static_cast<uint32_t>((bit_offset + bits + 7) / 8) > max_size)
            {
                slave_error("PDO::parsePdoMap mapping size exceeds buffer size\n");
                return false;
            }

            // ETG.1000.6 Tables 74/75: index 0 is a gap (no mapped object).
            if (index == 0)
            {
                bit_offset += bits;
                continue;
            }

            auto [od_obj, od_entry] = CoE::findObject(dict, index, sub);
            if (not od_entry)
            {
                return false;
            }

            out.push_back({od_entry, bit_offset, bits});
            bit_offset += bits;
        }

        return true;
    }

    bool PDO::collectMapping(CoE::Dictionary& dict, uint16_t assign_idx, uint32_t max_size, uint32_t sm_length, std::vector<MappedEntry>& out)
    {
        uint16_t bit_offset = 0;
        for (auto pdo : parseAssignment(dict, assign_idx))
        {
            if (not parsePdoMap(dict, pdo, bit_offset, max_size, out))
            {
                return false;
            }
        }
        if (isAssigned(dict, assign_idx) and ((bit_offset + 7) / 8 != sm_length))
        {
            return false;
        }
        return true;
    }

    void PDO::releaseMapping()
    {
        for (auto const& bound : bound_entries_)
        {
            CoE::Entry* entry = bound.entry;
            if (not entry->is_mapped)
            {
                continue;   // The same OD entry can appear more than once.
            }
            std::size_t size = (entry->bitlen + 7) / 8;
            if (size == 0)
            {
                size = 1;
            }
            std::size_t mapped_size = std::min<std::size_t>(size, (bound.bits + 7) / 8);
            void* storage = std::calloc(1, size);
            std::memcpy(storage, entry->data, mapped_size);
            entry->data = storage;
            entry->is_mapped = false;
        }
        bound_entries_.clear();
    }

    void PDO::bindMapping(std::vector<MappedEntry> const& mapping, void* buffer)
    {
        for (auto const& mapped : mapping)
        {
            CoE::Entry* od_entry = mapped.entry;
            bound_entries_.push_back(mapped);
            void* old_data = od_entry->data;
            bool old_is_mapped = od_entry->is_mapped;

            uint8_t* new_ptr = static_cast<uint8_t*>(buffer) + (mapped.bit_offset / 8);

            od_entry->data = new_ptr;
            od_entry->is_mapped = true;  // now aliases the process image; dtor must not free it

            if (old_data)
            {
                std::memcpy(new_ptr, old_data, (mapped.bits + 7) / 8);  // sub-byte entries occupy 1 byte

                if (not old_is_mapped)
                {
                    std::free(old_data);
                }
            }
        }
    }

    bool PDO::collectMappings(CoE::Dictionary& dict, std::vector<SyncManagerConfig> const& sms, uint32_t max_size, std::vector<MappedEntry>& out)
    {
        // Assignment object is 0x1C10 + SM index (ETG.1000.6), not a fixed SM2/SM3:
        // a mailboxless terminal carries process data on SM0/SM1. With several contiguous SMs,
        // each one has its own assignment and its entries follow those of the previous SM.
        uint32_t base = 0;  // in bytes
        for (auto const& sm : sms)
        {
            std::vector<MappedEntry> sm_entries;
            uint16_t assign_idx = static_cast<uint16_t>(0x1C10 + sm.index);
            if (not collectMapping(dict, assign_idx, max_size, sm.length, sm_entries))
            {
                return false;
            }
            for (auto& entry : sm_entries)
            {
                entry.bit_offset = static_cast<uint16_t>(entry.bit_offset + base * 8);
                if ((max_size > 0) and (((entry.bit_offset + entry.bits + 7u) / 8u) > max_size))
                {
                    slave_error("PDO::collectMappings mapping size exceeds buffer size\n");
                    return false;
                }
                out.push_back(entry);
            }
            base += sm.length;
        }
        return true;
    }

    StatusCode PDO::configureMapping(CoE::Dictionary& dict)
    {
        // Validate both directions before changing any dictionary entry.
        std::vector<MappedEntry> inputs;
        if (hasInput() and not collectMappings(dict, sm_inputs_, input_size_, inputs))
        {
            return StatusCode::INVALID_INPUT_CONFIGURATION;
        }

        std::vector<MappedEntry> outputs;
        if (hasOutput() and not collectMappings(dict, sm_outputs_, output_size_, outputs))
        {
            return StatusCode::INVALID_OUTPUT_CONFIGURATION;
        }

        releaseMapping();
        bindMapping(inputs, input_);
        bindMapping(outputs, output_);
        return StatusCode::ECAT_NO_ERROR;
    }
}
