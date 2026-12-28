#pragma once

#include <concepts>

namespace mapf {

template <typename T>
concept Cost = std::copyable<T>
               && std::totally_ordered<T>
               && requires
               {
                   { T::zero } -> std::convertible_to<T>;
                   { T::inf } -> std::convertible_to<T>;
               }
               && requires(const T a, const T b)
               {
                   { a + b } -> std::convertible_to<T>;
               };

}