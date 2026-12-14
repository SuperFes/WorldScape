#pragma once

namespace ws::model::detail {

template <class... Fs>
struct Overloaded : Fs... {
    using Fs::operator()...;
};

} // namespace ws::model::detail
