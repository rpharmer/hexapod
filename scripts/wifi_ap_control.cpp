// Explicit Windows AP request/check. No motor, credential export or profile writes.
#include <array>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <wlanapi.h>
#include <objbase.h>
#endif

using Mac = std::array<unsigned char, 6>;
int hex(wchar_t c) {
    if (c >= L'0' && c <= L'9') return c - L'0';
    if (c >= L'a' && c <= L'f') return c - L'a' + 10;
    if (c >= L'A' && c <= L'F') return c - L'A' + 10;
    throw std::invalid_argument("invalid hex digit");
}
Mac mac(const std::wstring& s) {
    if (s.size() != 17) throw std::invalid_argument("BSSID must have six colon-separated bytes");
    Mac m{}; bool any = false;
    for (size_t i = 0; i < m.size(); ++i) {
        if (i && s[3*i-1] != L':') throw std::invalid_argument("invalid BSSID separator");
        m[i] = static_cast<unsigned char>(16 * hex(s[3*i]) + hex(s[3*i+1])); any = any || m[i] != 0;
    }
    if (!any || (m[0] & 1)) throw std::invalid_argument("BSSID must be nonzero unicast");
    return m;
}
std::string mac_text(const Mac& m) {
    std::ostringstream s; s << std::hex << std::setfill('0');
    for (size_t i = 0; i < m.size(); ++i) { if (i) s << ':'; s << std::setw(2) << unsigned(m[i]); }
    return s.str();
}
std::string quoted(const std::wstring& text) {
    std::ostringstream s; s << '"';
    for (wchar_t c : text) {
        if (c >= 32 && c < 127 && c != L'"' && c != L'\\') s << char(c);
        else s << "\\u" << std::hex << std::setw(4) << std::setfill('0') << unsigned(c);
    }
    s << '"'; return s.str();
}
struct Options { std::wstring guid, profile; Mac target{}; bool connect{false}; };
Options options(const std::vector<std::wstring>& args) {
    Options o; bool have_mac = false;
    for (size_t i = 0; i < args.size(); ++i) {
        const auto& a = args[i];
        if (a == L"--connect") { o.connect = true; continue; }
        if (a != L"--interface-guid" && a != L"--profile" && a != L"--bssid")
            throw std::invalid_argument("unknown option");
        if (++i == args.size()) throw std::invalid_argument("missing option value");
        if (a == L"--interface-guid") o.guid = args[i];
        else if (a == L"--profile") o.profile = args[i];
        else { o.target = mac(args[i]); have_mac = true; }
    }
    if (!have_mac || o.profile.empty() || o.profile.size() > 255)
        throw std::invalid_argument("require --interface-guid, --profile and --bssid");
    if (o.guid.size() == 38 && o.guid.front() == L'{' && o.guid.back() == L'}')
        o.guid = o.guid.substr(1, 36);
    if (o.guid.size() != 36) throw std::invalid_argument("invalid interface GUID");
    for (size_t i = 0; i < 36; ++i) {
        const bool dash = i == 8 || i == 13 || i == 18 || i == 23;
        if (dash) { if (o.guid[i] != L'-') throw std::invalid_argument("invalid GUID separator"); }
        else (void)hex(o.guid[i]);
    }
    return o;
}
void self_test() {
    int checks = 0;
    const auto check = [&checks](bool v) { ++checks; if (!v) throw std::runtime_error("policy check failed"); };
    check(mac_text(mac(L"DA:D8:E5:CD:3D:2A")) == "da:d8:e5:cd:3d:2a");
    check(quoted(L"a\"\\\n") == "\"a\\u0022\\u005c\\u000a\"");
    const std::vector<std::wstring> good{L"--interface-guid", L"2e9219f7-669d-4c8c-bac8-97cafe297bdd",
        L"--profile", L"test", L"--bssid", L"DA:D8:E5:CD:3D:2A"};
    check(!options(good).connect);
    auto connect = good; connect.push_back(L"--connect"); check(options(connect).connect);
    for (const auto& bad : {L"00:00:00:00:00:00", L"ff:ff:ff:ff:ff:ff", L"da-d8-e5-cd-3d-2a", L"da:d8:e5:cd:3d:zz"}) {
        bool rejected = false; try { (void)mac(bad); } catch (...) { rejected = true; } check(rejected);
    }
    for (auto bad : {std::vector<std::wstring>{}, std::vector<std::wstring>{L"--connect"},
                    std::vector<std::wstring>{L"--bssid"}}) {
        bool rejected = false; try { (void)options(bad); } catch (...) { rejected = true; } check(rejected);
    }
    std::cout << checks << " Wi-Fi AP policy checks passed\n";
}
#ifdef _WIN32
struct Session {
    HANDLE handle{};
    Session() { DWORD version{}; const auto rc = WlanOpenHandle(2, nullptr, &version, &handle);
        if (rc) throw std::runtime_error("WlanOpenHandle error " + std::to_string(rc)); }
    ~Session() { if (handle) WlanCloseHandle(handle, nullptr); }
};
struct Connection { bool connected{false}; std::wstring profile; Mac bssid{}; unsigned signal{}; };
Connection current(HANDLE h, const GUID& g) {
    DWORD bytes{}; void* raw{}; WLAN_OPCODE_VALUE_TYPE type{};
    const auto rc = WlanQueryInterface(h, &g, wlan_intf_opcode_current_connection, nullptr, &bytes, &raw, &type);
    if (rc == ERROR_INVALID_STATE) return {};
    if (rc) throw std::runtime_error("WlanQueryInterface error " + std::to_string(rc));
    if (bytes < sizeof(WLAN_CONNECTION_ATTRIBUTES)) { WlanFreeMemory(raw); throw std::runtime_error("short WLAN status"); }
    const auto* a = static_cast<const WLAN_CONNECTION_ATTRIBUTES*>(raw);
    Connection c; c.connected = a->isState == wlan_interface_state_connected;
    c.profile = a->strProfileName; c.signal = a->wlanAssociationAttributes.wlanSignalQuality;
    for (size_t i = 0; i < 6; ++i) c.bssid[i] = a->wlanAssociationAttributes.dot11Bssid[i];
    WlanFreeMemory(raw); return c;
}
bool matches(const Connection& c, const std::wstring& profile, const Mac& target) {
    return c.connected && c.profile == profile && c.bssid == target;
}
DWORD request(HANDLE h, const GUID& g, const std::wstring& profile, const Mac& target) {
    DOT11_BSSID_LIST list{}; list.Header.Type = NDIS_OBJECT_TYPE_DEFAULT;
    list.Header.Revision = DOT11_BSSID_LIST_REVISION_1; list.Header.Size = sizeof(list);
    list.uNumOfEntries = list.uTotalNumOfEntries = 1;
    for (size_t i = 0; i < 6; ++i) list.BSSIDs[0][i] = target[i];
    WLAN_CONNECTION_PARAMETERS p{}; p.wlanConnectionMode = wlan_connection_mode_profile;
    p.strProfile = profile.c_str(); p.pDesiredBssidList = &list;
    p.dot11BssType = dot11_BSS_type_infrastructure;
    return WlanConnect(h, &g, &p, nullptr);
}
bool wait_match(HANDLE h, const GUID& g, const std::wstring& profile, const Mac& target) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(15);
    do { if (matches(current(h, g), profile, target)) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    } while (std::chrono::steady_clock::now() < end);
    return false;
}
int run(const Options& o) {
    Session session; GUID g{}; const auto text = L"{" + o.guid + L"}";
    if (FAILED(IIDFromString(text.c_str(), &g))) throw std::invalid_argument("invalid GUID");
    const auto before = current(session.handle, g);
    bool requested = false, rollback_attempted = false, rollback_ok = false;
    bool ok = matches(before, o.profile, o.target);
    if (!ok && o.connect) {
        requested = true;
        try {
            ok = request(session.handle, g, o.profile, o.target) == ERROR_SUCCESS &&
                wait_match(session.handle, g, o.profile, o.target);
        } catch (...) { ok = false; }
        if (!ok && before.connected) {
            rollback_attempted = true;
            try {
                rollback_ok = request(session.handle, g, before.profile, before.bssid) == ERROR_SUCCESS &&
                    wait_match(session.handle, g, before.profile, before.bssid);
            } catch (...) { rollback_ok = false; }
        }
    }
    const auto after = current(session.handle, g);
    const bool verified = ok && matches(after, o.profile, o.target);
    std::cout << "{\"schema_version\":1,\"interface_guid\":" << quoted(o.guid)
        << ",\"profile\":" << quoted(after.profile) << ",\"bssid\":\"" << mac_text(after.bssid)
        << "\",\"signal_percent\":" << after.signal << ",\"matched\":" << (verified ? "true" : "false")
        << ",\"connection_requested\":" << (requested ? "true" : "false")
        << ",\"rollback_attempted\":" << (rollback_attempted ? "true" : "false")
        << ",\"rollback_ok\":" << (rollback_ok ? "true" : "false") << "}\n";
    return verified ? 0 : 1;
}
int wmain(int argc, wchar_t** argv) {
    try {
        if (argc == 2 && std::wstring(argv[1]) == L"--self-test") { self_test(); return 0; }
        std::vector<std::wstring> args(argv + 1, argv + argc); return run(options(args));
    } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 2; }
}
#else
int main(int argc, char** argv) {
    try { if (argc == 2 && std::string(argv[1]) == "--self-test") { self_test(); return 0; }
        throw std::runtime_error("Windows only; Linux builds support --self-test only");
    } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 2; }
}
#endif
