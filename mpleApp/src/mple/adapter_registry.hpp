#pragma once
#include <string>
#include "mple/adapter.hpp"

namespace mple {

/// \brief Registers an Adapter in the global registry under the given name.
///
/// Overwrites any existing entry with the same name. The registry does not take
/// ownership of `adapter`; the caller must ensure it outlives any Driver using it.
///
/// \param adapter Non-owning pointer to the Adapter instance to register.
/// \param name Lookup name used by Driver / MpleConfig to find the adapter.
void register_adapter(Adapter* adapter, const std::string& name);

/// \brief Finds a registered Adapter by name.
/// \param name Name under which the adapter was registered.
/// \return Pointer to the registered Adapter if found, otherwise nullptr.
Adapter* find_adapter(const std::string& name);

} // namespace mple
