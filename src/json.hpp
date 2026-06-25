#pragma once
#include <string>
#include <vector>
#include <utility>
#include <cstdlib>
#include <cstdio>

// Minimal JSON for this project: objects, arrays, numbers and strings. Enough to
// read the given input format and write answer.json. Not a general library.
struct Json {
    enum Type { Null, Number, String, Array, Object };
    Type type = Null;
    double num = 0.0;
    std::string str;
    std::vector<Json> arr;
    std::vector<std::pair<std::string, Json>> obj;   // insertion order is kept

    const Json& operator[](const std::string& key) const {
        for (const auto& kv : obj) if (kv.first == key) return kv.second;
        static const Json null;
        return null;
    }
    const Json& operator[](size_t i) const { return arr[i]; }
    double number() const { return num; }
};

// --- parsing ---
struct JsonReader {
    const std::string& s;
    size_t i = 0;
    explicit JsonReader(const std::string& text) : s(text) {}

    void skip() { while (i < s.size() && (s[i]==' '||s[i]=='\t'||s[i]=='\n'||s[i]=='\r')) i++; }

    std::string readString() {            // expects s[i] == '"'
        i++;
        std::string out;
        while (i < s.size() && s[i] != '"') {
            if (s[i] == '\\') i++;        // keep the escaped char verbatim
            out += s[i++];
        }
        i++;                              // closing quote
        return out;
    }

    Json readValue() {
        skip();
        char c = s[i];
        if (c == '{') return readObject();
        if (c == '[') return readArray();
        if (c == '"') { Json j; j.type = Json::String; j.str = readString(); return j; }
        Json j; j.type = Json::Number;
        size_t start = i;
        while (i < s.size()) {
            char d = s[i];
            if ((d>='0'&&d<='9')||d=='-'||d=='+'||d=='.'||d=='e'||d=='E') i++;
            else break;
        }
        j.num = std::strtod(s.substr(start, i - start).c_str(), nullptr);
        return j;
    }

    Json readArray() {
        Json j; j.type = Json::Array;
        i++; skip();
        if (s[i] == ']') { i++; return j; }
        while (true) {
            j.arr.push_back(readValue());
            skip();
            if (s[i] == ',') { i++; continue; }
            i++;                          // ']'
            break;
        }
        return j;
    }

    Json readObject() {
        Json j; j.type = Json::Object;
        i++; skip();
        if (s[i] == '}') { i++; return j; }
        while (true) {
            skip();
            std::string key = readString();
            skip();
            i++;                          // ':'
            j.obj.emplace_back(key, readValue());
            skip();
            if (s[i] == ',') { i++; continue; }
            i++;                          // '}'
            break;
        }
        return j;
    }
};

inline Json jsonParse(const std::string& text) {
    JsonReader r(text);
    r.skip();
    return r.readValue();
}

// --- writing (compact, valid JSON, full double precision) ---
inline void jsonDump(const Json& j, std::string& out) {
    char buf[32];
    switch (j.type) {
        case Json::Number:
            snprintf(buf, sizeof buf, "%.17g", j.num);
            out += buf; break;
        case Json::String:
            out += '"'; out += j.str; out += '"'; break;
        case Json::Array:
            out += '[';
            for (size_t k = 0; k < j.arr.size(); ++k) { if (k) out += ','; jsonDump(j.arr[k], out); }
            out += ']'; break;
        case Json::Object:
            out += '{';
            for (size_t k = 0; k < j.obj.size(); ++k) {
                if (k) out += ',';
                out += '"'; out += j.obj[k].first; out += "\":";
                jsonDump(j.obj[k].second, out);
            }
            out += '}'; break;
        default: out += "null";
    }
}

// small helpers to build values for output
inline Json jNum(double x) { Json j; j.type = Json::Number; j.num = x; return j; }
inline Json jArr() { Json j; j.type = Json::Array;  return j; }
inline Json jObj() { Json j; j.type = Json::Object; return j; }
