#include "main.h"

#include "ST-LIB.hpp"
#include "ErrorHandler/ErrorHandler.hpp"
#include "Communications/Packets/DataPackets.hpp"
#include "Communications/Packets/OrderPackets.hpp"

using namespace ST_LIB;

constexpr auto led = ST_LIB::DigitalOutputDomain::DigitalOutput(ST_LIB::PB0);

float protection_value = 10.0f;
inline constexpr auto soc_protection =
  Protections::protection<"Value", protection_value>(
    Protections::Rules::range(20.0f, 80.0f, 25.0f, 75.0f)
  );

#ifdef STLIB_ETH
#if defined(USE_PHY_LAN8742)
constexpr auto eth = EthernetDomain::Ethernet(
    EthernetDomain::PINSET_H10,
    "00:80:e1:00:01:07",
    "192.168.1.7",
    "255.255.0.0"
);
#elif defined(USE_PHY_LAN8700)
constexpr auto eth = EthernetDomain::Ethernet(
    EthernetDomain::PINSET_H10,
    "00:80:e1:00:01:07",
    "192.168.1.7",
    "255.255.0.0"
);
#elif defined(USE_PHY_KSZ8041)
constexpr auto eth = EthernetDomain::Ethernet(
    EthernetDomain::PINSET_H11,
    "00:80:e1:00:01:07",
    "192.168.1.7",
    "255.255.0.0"
);
#else
#error "No PHY selected for Ethernet pinset selection"
#endif
using MainBoard = ST_LIB::Board<ST_LIB::DefaultFaultPolicy, soc_protection, eth, led>;
#else
using MainBoard = ST_LIB::Board<ST_LIB::DefaultFaultPolicy, soc_protection, led>;
#endif

bool should_send_fault = false;
bool should_check_protections = false;
void send_messages(void)
{
    INFO("Mensaje info");
    WARNING("Mensaje warn");
    if(should_send_fault) {
        FAULT("Mensaje fault");
    }
}

int32_t value_int;
uint32_t value_uint;
bool value_bool;
float value_float;
DataPackets::value_enum value_enum;

void send_udp_packets(void)
{
    value_int += 1;
    value_uint += 1;
    value_bool = (value_bool + 1) % 2;
    value_float += 1;
    value_enum = (DataPackets::value_enum)(((int)value_enum + 1) % (int)DataPackets::value_enum::I);

    DataPackets::control_station_udp->send_packet(*DataPackets::packet_udp_packet);
    DataPackets::control_station_udp->send_packet(*DataPackets::packet_udp_int_packet);
    DataPackets::control_station_udp->send_packet(*DataPackets::packet_udp_uint_packet);
    DataPackets::control_station_udp->send_packet(*DataPackets::packet_udp_bool_packet);
    DataPackets::control_station_udp->send_packet(*DataPackets::packet_udp_float_packet);
    DataPackets::control_station_udp->send_packet(*DataPackets::packet_udp_enum_packet);
}

ST_LIB::DigitalOutputDomain::Instance *led_instance;

#ifndef EXAMPLE_SELECTED
int main(void) {
    MainBoard::init();

    led_instance = &MainBoard::instance_of<led>();
    auto eth_instance = &MainBoard::instance_of<eth>();

    double period = 1.0;
    double period_values = 1.0 / 100.0;
    DataPackets::state state;

    DataPackets::packet_udp_init(period, period_values, state);
    DataPackets::packet_udp_int_init(value_int);
    DataPackets::packet_udp_uint_init(value_uint);
    DataPackets::packet_udp_bool_init(value_bool);
    DataPackets::packet_udp_float_init(value_float);
    DataPackets::packet_udp_enum_init(value_enum);
    DataPackets::start();

    OrderPackets::set_period_init(period);
    OrderPackets::set_period_values_init(period_values);
    OrderPackets::toggle_fault_msg_init();
    OrderPackets::toggle_protection_fault_msg_init();
    OrderPackets::toggle_all_messages_init();
    OrderPackets::toggle_sample_packets_init();
    OrderPackets::start();

    uint16_t id = Scheduler::register_task((uint32_t)(period * 1'000'000.0), send_messages);
    uint16_t id_values = Scheduler::register_task((uint32_t)(period_values * 1'000'000.0), send_udp_packets);

    Scheduler::register_task(200'000, []{ led_instance->toggle(); });
    Scheduler::register_task(30'000'000, []{
        if(should_check_protections) {
            MainBoard::evaluate_protections();
        }
    });

    while (1) {
        eth_instance->update();
        Scheduler::update();
        FaultController::check_transitions();
        Diagnostics::Hub::flush();

        if(OrderPackets::control_station_tcp->is_connected()) {
            state = DataPackets::state::connected;
        } else {
            state = DataPackets::state::connecting;
        }

        if(FaultController::is_faulted()) {
            state = DataPackets::state::fault;
        }

        if(OrderPackets::toggle_fault_msg_flag) {
            should_send_fault = !should_send_fault;
            OrderPackets::toggle_fault_msg_flag = false;
        }

        if(OrderPackets::toggle_protection_fault_msg_flag) {
            should_check_protections = !should_check_protections;
            OrderPackets::toggle_protection_fault_msg_flag = false;
        }

        if(OrderPackets::set_period_flag) {
            Scheduler::unregister_task(id);
            uint32_t period_us = (uint32_t)(period * 1'000'000.0);
            id = Scheduler::register_task(period_us, send_messages);

            OrderPackets::set_period_flag = false;
        }

        if(OrderPackets::set_period_values_flag) {
            Scheduler::unregister_task(id_values);
            uint32_t period_us = (uint32_t)(period_values * 1'000'000.0);
            id_values = Scheduler::register_task(period_us, send_udp_packets);

            OrderPackets::set_period_values_flag = false;
        }

        if(OrderPackets::toggle_all_messages_flag) {
            if(!Scheduler::unregister_task(id)) {
                uint32_t period_us = (uint32_t)(period * 1'000'000.0);
                id = Scheduler::register_task(period_us, send_messages);
            }

            OrderPackets::toggle_all_messages_flag = false;
        }

        if(OrderPackets::toggle_sample_packets_flag) {
            if(!Scheduler::unregister_task(id_values)) {
                uint32_t period_us = (uint32_t)(period_values * 1'000'000.0);
                id_values = Scheduler::register_task(period_us, send_udp_packets);
            }

            OrderPackets::toggle_sample_packets_flag = false;
        }
    }
}
#endif

extern "C" void Error_Handler(void) {
    PANIC("HAL error handler triggered");
    while (1) {
    }
}
