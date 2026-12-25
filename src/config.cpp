#include "o6n/config.hpp"
#include <yaml.h>
#include <charconv>
#include <cstdio>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>

namespace o6n {
namespace {
using Fields = std::map<std::string, yaml_node_t*>;
std::string scalar(yaml_node_t* node) {
    if (!node || node->type != YAML_SCALAR_NODE) throw std::runtime_error("expected YAML scalar");
    return {reinterpret_cast<char*>(node->data.scalar.value), node->data.scalar.length};
}
Fields fields(yaml_document_t& doc, yaml_node_t* node, const std::set<std::string>& allowed) {
    if (!node || node->type != YAML_MAPPING_NODE) throw std::runtime_error("expected YAML mapping");
    Fields result;
    for (auto* pair = node->data.mapping.pairs.start; pair != node->data.mapping.pairs.top; ++pair) {
        auto key = scalar(yaml_document_get_node(&doc, pair->key));
        if (!allowed.count(key) || !result.emplace(key, yaml_document_get_node(&doc, pair->value)).second)
            throw std::runtime_error("unknown or duplicate YAML field: " + key);
    }
    return result;
}
yaml_node_t* required(const Fields& map, const std::string& key) {
    auto found = map.find(key);
    if (found == map.end()) throw std::runtime_error("missing YAML field: " + key);
    return found->second;
}
std::string text(const Fields& map, const std::string& key) {
    auto value = scalar(required(map, key));
    if (value.empty()) throw std::runtime_error("empty YAML field: " + key);
    return value;
}
int integer(yaml_node_t* node) {
    auto value = scalar(node);
    int result = 0;
    auto parsed = std::from_chars(value.data(), value.data() + value.size(), result);
    if (parsed.ec != std::errc{} || parsed.ptr != value.data() + value.size())
        throw std::runtime_error("expected integer: " + value);
    return result;
}
std::vector<yaml_node_t*> sequence(yaml_document_t& doc, yaml_node_t* node) {
    if (!node || node->type != YAML_SEQUENCE_NODE) throw std::runtime_error("expected YAML sequence");
    std::vector<yaml_node_t*> result;
    for (auto* item = node->data.sequence.items.start; item != node->data.sequence.items.top; ++item)
        result.push_back(yaml_document_get_node(&doc, *item));
    if (result.empty()) throw std::runtime_error("empty YAML sequence");
    return result;
}
Config decode(yaml_document_t& doc) {
    auto root = fields(doc, yaml_document_get_root_node(&doc), {"buses", "devices", "timing"});
    Config result;
    if (root.count("timing")) {
        auto timing = fields(doc, root.at("timing"),
                             {"control_period_ms", "monitor_period_ms", "feedback_timeout_ms", "command_timeout_ms"});
        const std::map<std::string, Period*> destinations{
            {"control_period_ms", &result.timing.control_period},
            {"monitor_period_ms", &result.timing.monitor_period},
            {"feedback_timeout_ms", &result.timing.feedback_timeout},
            {"command_timeout_ms", &result.timing.command_timeout}};
        for (const auto& [key, node] : timing) {
            int value = integer(node);
            if (value <= 0) throw std::runtime_error("timing must be positive: " + key);
            *destinations.at(key) = Period{value};
        }
    }
    std::set<std::string> bus_names, paths, device_names;
    for (auto* node : sequence(doc, required(root, "buses"))) {
        auto map = fields(doc, node, {"name", "type", "address", "frequency_hz"});
        BusConfig bus{text(map, "name"), text(map, "type"), text(map, "address"),
                      integer(required(map, "frequency_hz"))};
        if (!bus_names.insert(bus.name).second || !paths.insert(bus.address).second ||
            bus.frequency_hz <= 0 || bus.frequency_hz > 1000000)
            throw std::runtime_error("invalid/duplicate bus or frequency: " + bus.name);
        result.buses.push_back(std::move(bus));
    }
    std::set<std::pair<std::string, int>> used_addresses;
    for (auto* node : sequence(doc, required(root, "devices"))) {
        auto map = fields(doc, node, {"name", "type", "bus", "address", "addresses", "read_only"});
        DeviceConfig device{text(map, "name"), text(map, "type"), text(map, "bus"), {}, true};
        if (!device_names.insert(device.name).second || !bus_names.count(device.bus))
            throw std::runtime_error("duplicate device or unknown bus: " + device.name);
        if (map.count("address") == map.count("addresses"))
            throw std::runtime_error("specify address or addresses: " + device.name);
        if (map.count("address")) device.addresses.push_back(integer(map.at("address")));
        else for (auto* address : sequence(doc, map.at("addresses"))) device.addresses.push_back(integer(address));
        for (int address : device.addresses) {
            if (!used_addresses.emplace(device.bus, address).second)
                throw std::runtime_error("duplicate communication address: " + device.name);
        }
        if (map.count("read_only")) {
            auto value = scalar(map.at("read_only"));
            if (value != "true" && value != "false") throw std::runtime_error("read_only must be true or false");
            device.read_only = value == "true";
        }
        result.devices.push_back(std::move(device));
    }
    return result;
}
} // namespace

Config load_config(const std::string& path) {
    auto close_file = [](FILE* file) { std::fclose(file); };
    std::unique_ptr<FILE, decltype(close_file)> file(std::fopen(path.c_str(), "rb"), close_file);
    if (!file) throw std::runtime_error("cannot open config: " + path);
    yaml_parser_t parser;
    if (!yaml_parser_initialize(&parser)) throw std::bad_alloc();
    struct ParserGuard { yaml_parser_t* p; ~ParserGuard() { yaml_parser_delete(p); } } parser_guard{&parser};
    yaml_parser_set_input_file(&parser, file.get());
    yaml_document_t doc;
    if (!yaml_parser_load(&parser, &doc))
        throw std::runtime_error("YAML line " + std::to_string(parser.problem_mark.line + 1) + ": " +
                                 (parser.problem ? parser.problem : "parse error"));
    struct DocGuard { yaml_document_t* d; ~DocGuard() { yaml_document_delete(d); } } doc_guard{&doc};
    auto result = decode(doc);
    // 拒绝第二份文档，避免后半份配置被悄悄忽略。
    yaml_document_t extra;
    if (!yaml_parser_load(&parser, &extra)) throw std::runtime_error("invalid YAML trailing document");
    DocGuard extra_guard{&extra};
    if (yaml_document_get_root_node(&extra)) throw std::runtime_error("only one YAML document is supported");
    return result;
}
} // namespace o6n
