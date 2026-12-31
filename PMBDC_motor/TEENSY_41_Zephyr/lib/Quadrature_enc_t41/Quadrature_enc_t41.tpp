#include "Quadrature_enc_t41.h"

template <typename T>
Quadrature_enc_t41<T>::Quadrature_enc_t41(uint8_t enc_ch, uint8_t pinA, uint8_t pinB) : m_enc_ch(enc_ch), m_pinA(pinA), m_pinB(pinB), m_encoder(enc_ch, pinA, pinB)
{
}

template <typename T>
void Quadrature_enc_t41<T>::config(uint64_t cprOutput, bool reverse)
{
    m_cprOutput = cprOutput;
    m_reverse = reverse;
}

template <typename T>
void Quadrature_enc_t41<T>::init()
{
    m_encoder.setInitConfig();
    m_encoder.init();
}

template <typename T>
void Quadrature_enc_t41<T>::update()
{
    m_count = m_encoder.read() * (m_reverse ? -1 : 1);
    m_angle = static_cast<T>(m_count) / static_cast<T>(m_cprOutput) * 2.0 * 3.1415926535897932384626433832795;
}

template <typename T>
int64_t Quadrature_enc_t41<T>::getCount()
{
    return m_count;
}

template <typename T>
T Quadrature_enc_t41<T>::getAngle()
{
    return m_angle;
}
