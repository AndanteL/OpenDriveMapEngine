#pragma once
#include "Utils.hpp"
#include "XmlNode.h"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <set>
#include <string>

namespace odr
{

struct JunctionLaneLink
{
    JunctionLaneLink(int from, int to);

    int from = 0;
    int to = 0;
};

struct JunctionLaneLinkLess
{
    bool operator()(const JunctionLaneLink& lhs, const JunctionLaneLink& rhs) const
    {
        return compare_class_members(lhs, rhs, std::less<void>(), &JunctionLaneLink::from, &JunctionLaneLink::to);
    }
};

} // namespace odr

namespace std
{
template<>
struct less<odr::JunctionLaneLink> : odr::JunctionLaneLinkLess
{
};
} // namespace std

namespace odr
{

struct JunctionConnection
{
    enum ContactPoint
    {
        ContactPoint_None,
        ContactPoint_Start,
        ContactPoint_End
    };

    JunctionConnection(std::string id, std::string incoming_road, std::string connecting_road, ContactPoint contact_point);

    std::string  id = "";
    std::string  incoming_road = "";
    std::string  connecting_road = "";
    ContactPoint contact_point = ContactPoint_None;

    std::set<JunctionLaneLink, JunctionLaneLinkLess> lane_links;
};

struct JunctionPriority
{
    JunctionPriority(std::string high, std::string low);

    std::string high = "";
    std::string low = "";
};

struct JunctionPriorityLess
{
    bool operator()(const JunctionPriority& lhs, const JunctionPriority& rhs) const
    {
        return compare_class_members(lhs, rhs, std::less<void>(), &JunctionPriority::high, &JunctionPriority::low);
    }
};

} // namespace odr

namespace std
{
template<>
struct less<odr::JunctionPriority> : odr::JunctionPriorityLess
{
};
} // namespace std

namespace odr
{

struct JunctionController
{
    JunctionController(std::string id, std::string type, std::uint32_t sequence);

    std::string   id = "";
    std::string   type = "";
    std::uint32_t sequence = 0;
};

class Junction : public XmlNode
{
public:
    Junction(std::string name, std::string id);

    std::string name = "";
    std::string id = "";

    std::map<std::string, JunctionConnection> id_to_connection;
    std::map<std::string, JunctionController> id_to_controller;
    std::set<JunctionPriority, JunctionPriorityLess> priorities;
};

} // namespace odr
