#include <cstdint>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

constexpr char HEX[] = "0123456789ABCDEF";

bool is_hex(char ch) {
    return (ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'f') ||
           (ch >= 'A' && ch <= 'F');
}

void write_hex(std::ostream& out, const std::string& value) {
    for (unsigned char ch : value) {
        out.put(HEX[ch >> 4]);
        out.put(HEX[ch & 15]);
    }
}

bool valid_unicode_escape(const std::string& iri, std::size_t offset) {
    if (offset + 1 >= iri.size()) return false;
    const auto kind = iri[offset + 1];
    const std::size_t digits = kind == 'u' ? 4 : kind == 'U' ? 8 : 0;
    if (!digits || offset + 2 + digits > iri.size()) return false;
    for (std::size_t j = offset + 2; j < offset + 2 + digits; ++j) {
        if (!is_hex(iri[j])) return false;
    }
    return true;
}

bool forbidden(unsigned char ch) {
    return ch <= 0x20 || ch == '"' || ch == '<' || ch == '{' ||
           ch == '}' || ch == '|' || ch == '^' || ch == '`';
}

std::string repair_iri(const std::string& iri) {
    std::string repaired;
    repaired.reserve(iri.size());
    for (std::size_t i = 0; i < iri.size(); ++i) {
        const auto ch = static_cast<unsigned char>(iri[i]);
        if (forbidden(ch) || (ch == '\\' && !valid_unicode_escape(iri, i))) {
            repaired.push_back('%');
            repaired.push_back(HEX[ch >> 4]);
            repaired.push_back(HEX[ch & 15]);
        } else {
            repaired.push_back(static_cast<char>(ch));
        }
    }
    return repaired;
}

int main(int argc, char** argv) {
    if (argc != 3) {
        std::cerr << "usage: dbpedia_iri_repair AUDIT_TSV STATS_JSON\n";
        return 2;
    }
    std::ios::sync_with_stdio(false);
    std::cin.tie(nullptr);
    std::ofstream audit(argv[1]);
    if (!audit) return 2;
    audit << "line\toriginal_iri_utf8_hex\trepaired_iri_utf8_hex\n";
    std::uint64_t lines = 0, changed_lines = 0, changed_iris = 0;
    std::string line;
    while (std::getline(std::cin, line)) {
        ++lines;
        bool changed = false;
        std::string output;
        output.reserve(line.size());
        for (std::size_t i = 0; i < line.size();) {
            const char ch = line[i];
            if (ch == '#') {
                output.append(line, i);
                break;
            }
            if (ch == '"' || ch == '\'') {
                // In the archived line-based Turtle/N-Triples input, a quoted
                // literal is opaque, including embedded angle brackets.
                const auto begin = i++;
                while (i < line.size()) {
                    if (line[i] == '\\' && i + 1 < line.size()) {
                        i += 2;
                    } else if (line[i++] == ch) {
                        break;
                    }
                }
                output.append(line, begin, i - begin);
                continue;
            }
            if (ch != '<') {
                output.push_back(ch);
                ++i;
                continue;
            }
            const auto end = line.find('>', i + 1);
            if (end == std::string::npos) {
                std::cerr << "Unterminated IRI on line " << lines << "\n";
                return 3;
            }
            auto iri = line.substr(i + 1, end - i - 1);
            auto repaired = repair_iri(iri);
            if (repaired != iri) {
                changed = true;
                ++changed_iris;
                audit << lines << '\t';
                write_hex(audit, iri);
                audit << '\t';
                write_hex(audit, repaired);
                audit << '\n';
            }
            output.push_back('<');
            output.append(repaired);
            output.push_back('>');
            i = end + 1;
        }
        changed_lines += changed;
        std::cout << output << '\n';
        if (!std::cout || !audit) return 4;
    }
    std::cout.flush();
    audit.flush();
    if (!std::cin.eof() || !std::cout || !audit) return 4;
    std::ofstream stats(argv[2]);
    stats << "{\n  \"input_lines\": " << lines
          << ",\n  \"output_lines\": " << lines
          << ",\n  \"repaired_lines\": " << changed_lines
          << ",\n  \"repaired_iri_occurrences\": " << changed_iris
          << "\n}\n";
    return stats ? 0 : 4;
}
