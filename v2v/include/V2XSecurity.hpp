// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#ifndef SECURITY_H
#define SECURITY_H

#include <memory>
#include <stdexcept>
#include <openssl/ec.h>
#include <openssl/evp.h>

/**
 * @file Security.h
 * @brief Cryptographic helper functions for V2X message authentication.
 *
 * This module provides utility functions for performing common cryptographic
 * operations used in V2X systems, including:
 *
 * - Elliptic curve key generation
 * - Digital signature creation
 * - Signature verification
 *
 * The implementation uses the OpenSSL EVP interface and SHA-256 hashing.
 */

namespace V2XSecurity {

    /**
     * @brief Custom deleter for OpenSSL objects used with smart pointers.
     *
     * OpenSSL objects are typically allocated using custom allocation
     * functions and must be freed using corresponding OpenSSL free
     * functions. This functor allows OpenSSL structures to be safely
     * managed using `std::unique_ptr`.
     *
     * Supported object types:
     * - EVP_MD_CTX
     * - EVP_PKEY_CTX
     * - EVP_PKEY
     * - Generic OPENSSL allocated buffers
     */
    struct OpenSSLFree {

        /// Free a message digest context
        void operator() (EVP_MD_CTX *ctx) const {
            EVP_MD_CTX_free(ctx);
        }

        /// Free a key context
        void operator() (EVP_PKEY_CTX *ctx) const {
            EVP_PKEY_CTX_free(ctx);
        }

        /// Free a public/private key
        void operator() (EVP_PKEY *key) const {
            EVP_PKEY_free(key);
        }

        /// Free memory allocated by OpenSSL
        void operator() (void *ptr) const {
            OPENSSL_free(ptr);
        }
    };


    /**
     * @brief Sign a block of data using an elliptic curve key.
     *
     * This function computes a SHA-256 hash over the provided data and
     * generates a digital signature using the OpenSSL EVP signing API.
     *
     * Typical workflow:
     * 1. Create a keypair using create_ec_keypair().
     * 2. Serialize message data that must be signed.
     * 3. Call sign_data() to generate a signature.
     *
     * @param key       Pointer to the private signing key (EVP_PKEY).
     * @param sig       Buffer where the generated signature will be stored.
     * @param siglen    Output parameter containing the signature length.
     * @param tbs       Pointer to the data to be signed ("to-be-signed").
     * @param tbs_len   Length of the data to be signed.
     *
     * @throws std::runtime_error if any OpenSSL operation fails.
     */
    inline void sign_data(EVP_PKEY *key,
                          unsigned char *sig,
                          size_t &siglen,
                          unsigned char *tbs,
                          size_t &tbs_len) {

        std::unique_ptr<EVP_MD_CTX, OpenSSLFree> mdctx(EVP_MD_CTX_new());
        unsigned int md_len;
        unsigned char md_value[EVP_MAX_MD_SIZE];

        const EVP_MD *md = EVP_get_digestbyname("SHA256");

        if (EVP_DigestInit_ex(mdctx.get(), md, nullptr) == 0) {
            throw std::runtime_error("Failed to initialize hash digest");
        }
        if (EVP_DigestUpdate(mdctx.get(), tbs, tbs_len) == 0) {
            throw std::runtime_error("Failed to update hash digest");
        }
        if (EVP_DigestFinal_ex(mdctx.get(), md_value, &md_len) == 0) {
            throw std::runtime_error("Failed to finalize hash digest");
        }

        std::unique_ptr<EVP_PKEY_CTX, OpenSSLFree> ctx(EVP_PKEY_CTX_new(key, nullptr));

        if (!ctx) {
            throw std::runtime_error("Failed to create signing context");
        }
        if (EVP_PKEY_sign_init_ex(ctx.get(), nullptr) <= 0) {
            throw std::runtime_error("Failed to initialize signing context");
        }

        if (EVP_PKEY_sign(ctx.get(), nullptr, &siglen, md_value, md_len) <= 0) {
            throw std::runtime_error("Failed to determine signature size");
        }

        if (sig == nullptr) {
            throw std::runtime_error("Signature buffer is null");
        }

        if (EVP_PKEY_sign(ctx.get(), sig, &siglen, md_value, md_len) <= 0) {
            throw std::runtime_error("Signing operation failed");
        }
    }


    /**
     * @brief Verify a digital signature over a block of data.
     *
     * This function recomputes the SHA-256 hash of the input data and
     * verifies the provided signature using the given public key.
     *
     * @param verify_key    Pointer to the verification key (public key).
     * @param data          Pointer to the signed data.
     * @param data_len      Length of the signed data.
     * @param signature     Pointer to the signature.
     * @param sig_length    Length of the signature.
     *
     * @return
     * - **1** if verification succeeds
     * - **0** if verification fails
     * - **-1** if an OpenSSL error occurs
     */
    inline int verify_data(EVP_PKEY *verify_key,
                           unsigned char *data,
                           const size_t data_len,
                           unsigned char *signature,
                           const size_t sig_length) {

        std::unique_ptr<EVP_MD_CTX, OpenSSLFree> mdctx(EVP_MD_CTX_new());
        unsigned int md_len;
        unsigned char md_value[EVP_MAX_MD_SIZE];

        const EVP_MD *md = EVP_get_digestbyname("SHA256");

        if (EVP_DigestInit_ex(mdctx.get(), md, nullptr) == 0) {
            return -1;
        }
        if (EVP_DigestUpdate(mdctx.get(), data, data_len) == 0) {
            return -1;
        }
        if (EVP_DigestFinal_ex(mdctx.get(), md_value, &md_len) == 0) {
            return -1;
        }

        std::unique_ptr<EVP_PKEY_CTX, OpenSSLFree> ctx(EVP_PKEY_CTX_new(verify_key, nullptr));

        if (!ctx) {
            return -1;
        }
        if (EVP_PKEY_verify_init_ex(ctx.get(), nullptr) <= 0) {
            return -1;
        }

        if (EVP_PKEY_verify(ctx.get(), signature, sig_length, md_value, md_len) <= 0) {
            return 0;
        }

        return 1;
    }


    /**
     * @brief Generate an elliptic curve keypair.
     *
     * This function creates a new EC keypair using the
     * **NIST P-256 (prime256v1)** elliptic curve, which is commonly used
     * in V2X security standards.
     *
     * The generated keypair is stored in the provided `EVP_PKEY` smart pointer.
     *
     * @param key Smart pointer that will receive the generated keypair.
     *
     * @throws std::runtime_error if key generation fails.
     */
    inline void create_ec_keypair(std::unique_ptr<EVP_PKEY, OpenSSLFree> &key) {

        std::unique_ptr<EVP_PKEY_CTX, OpenSSLFree> pctx(
                EVP_PKEY_CTX_new_id(EVP_PKEY_EC, nullptr));

        if (!pctx) {
            throw std::runtime_error("Failed to create EVP_PKEY_CTX");
        }

        if (EVP_PKEY_keygen_init(pctx.get()) <= 0) {
            throw std::runtime_error("Failed to initialize keygen context");
        }

        if (EVP_PKEY_CTX_set_ec_paramgen_curve_nid(
                pctx.get(), NID_X9_62_prime256v1) <= 0) {
            throw std::runtime_error("Failed to set EC parameters");
        }

        EVP_PKEY *raw_key = nullptr;

        if (EVP_PKEY_keygen(pctx.get(), &raw_key) <= 0) {
            throw std::runtime_error("Failed to generate EC key");
        }

        key.reset(raw_key);
    }

}

#endif //SECURITY_H