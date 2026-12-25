// ledger.cu - the coupled step's ledger; see ledger.h.
#include "couple/ledger.h"

namespace couple {

const std::vector<std::string>& Ledger::columns() {
    static const std::vector<std::string> cols = {
#define AERO_LEDGER_NAME(type, name) #name,
        AERO_LEDGER_COLUMNS(AERO_LEDGER_NAME)
#undef AERO_LEDGER_NAME
    };
    return cols;
}

std::vector<double> Ledger::values(const LedgerRow& row) {
    return {
#define AERO_LEDGER_VALUE(type, name) double(row.name),
        AERO_LEDGER_COLUMNS(AERO_LEDGER_VALUE)
#undef AERO_LEDGER_VALUE
    };
}

void Ledger::append(const LedgerRow& row) {
    rows_.push_back(row);
    if (csv_.is_open()) csv_.row(values(row));   // S7 D6, A14: buffered; flush() (the runner's, once a frame) writes it out
}

void Ledger::open(const std::string& csv_path) {
    csv_.open(csv_path, columns());
    for (const LedgerRow& r : rows_) csv_.row(values(r));
    csv_.flush();
}

}  // namespace couple
