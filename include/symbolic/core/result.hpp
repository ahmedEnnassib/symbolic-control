#pragma once

#include <cstddef>
#include <optional>
#include <utility>
#include <variant>

#include <symbolic/core/error.hpp>

namespace symbolic {

template<class T>
class [[nodiscard]] Result {
public:
    static Result success(T value) {
        return Result(std::in_place_index<0>, std::move(value));
    }

    static Result failure(Error error) {
        return Result(std::in_place_index<1>, std::move(error));
    }

    Result(const Result&) = default;
    Result(Result&&) = default;

    Result& operator=(const Result&) = delete;
    Result& operator=(Result&&) = delete;

    bool has_value() const noexcept {
        return data_.index() == 0;
    }

    explicit operator bool() const noexcept {
        return has_value();
    }

    T& value() & {
        return std::get<0>(data_);
    }

    const T& value() const & {
        return std::get<0>(data_);
    }

    T&& value() && {
        return std::get<0>(std::move(data_));
    }

    Error& error() & {
        return std::get<1>(data_);
    }

    const Error& error() const & {
        return std::get<1>(data_);
    }

    Error&& error() && {
        return std::get<1>(std::move(data_));
    }

private:
    template<std::size_t I, class U>
    explicit Result(std::in_place_index_t<I> tag, U&& value)
        : data_(tag, std::forward<U>(value)) {}

    std::variant<T, Error> data_;
};

template<>
class [[nodiscard]] Result<void> {
public:
    static Result success() {
        return Result(std::nullopt);
    }

    static Result failure(Error error) {
        return Result(std::move(error));
    }

    Result(const Result&) = default;
    Result(Result&&) = default;

    Result& operator=(const Result&) = delete;
    Result& operator=(Result&&) = delete;

    bool has_value() const noexcept {
        return !error_.has_value();
    }

    explicit operator bool() const noexcept {
        return has_value();
    }

    void value() const {
        if (error_) {
            throw std::bad_variant_access{};
        }
    }

    Error& error() & {
        return error_.value();
    }

    const Error& error() const & {
        return error_.value();
    }

    Error&& error() && {
        return std::move(error_).value();
    }

private:
    explicit Result(std::optional<Error> error)
        : error_(std::move(error)) {}

    std::optional<Error> error_;
};

}