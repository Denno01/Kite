namespace Kite.Core.Compliance;

/// <summary>
/// EU UAS operator registration number as uploaded into a remote-identification system:
/// the public 16-character number (3-letter ISO country code, 12 alphanumeric characters, 1 checksum character)
/// followed by "-" and the 3 secret characters received at registration, e.g. "ITAxxxxxxxxxxxxc-abc".
///
/// The checksum character is computed with the Luhn mod-36 algorithm over the 12 base characters followed by the
/// 3 secret characters (alphabet 0-9a-z). This lets the drone check that the string was typed correctly without
/// knowing anything else. Verify the algorithm against EN 4709-002 / the EASA specification with your real D-Flight
/// number before relying on it; EASA Opinion 06/2026 proposes that a privately built drone must refuse to take off
/// when this consistency check fails.
/// </summary>
public sealed record OperatorRegistration(string CountryCode, string BaseCharacters, char Checksum, string SecretCharacters)
{
    private const string Alphabet = "0123456789abcdefghijklmnopqrstuvwxyz";

    /// <summary>Public registration number (16 characters) as displayed on the airframe / QR code.</summary>
    public string PublicNumber => CountryCode + BaseCharacters + Checksum;

    /// <summary>Full string including the secret part, as loaded into the remote-ID module.</summary>
    public override string ToString() => PublicNumber + "-" + SecretCharacters;

    /// <summary>Parses and verifies a full "XXX............c-sss" string.</summary>
    public static bool TryParse(string? text, out OperatorRegistration? registration, out string? error)
    {
        registration = null;
        error = null;
        if (string.IsNullOrWhiteSpace(text)) { error = "empty operator registration"; return false; }
        var s = text.Trim();
        var parts = s.Split('-');
        if (parts.Length != 2) { error = "expected the format <16-character number>-<3 secret characters>"; return false; }
        string pub = parts[0], secret = parts[1].ToLowerInvariant();
        if (pub.Length != 16) { error = "the public registration number must have 16 characters"; return false; }
        if (secret.Length != 3) { error = "the secret part must have 3 characters"; return false; }
        string country = pub[..3].ToUpperInvariant();
        if (!country.All(char.IsAsciiLetterUpper)) { error = "the first 3 characters must be the ISO 3166 alpha-3 country code"; return false; }
        string baseChars = pub.Substring(3, 12).ToLowerInvariant();
        char check = char.ToLowerInvariant(pub[15]);
        if (!(baseChars + check + secret).All(c => Alphabet.Contains(c)))
        {
            error = "only the characters 0-9 and a-z are allowed after the country code";
            return false;
        }
        char expected = ComputeChecksum(baseChars + secret);
        if (expected != check)
        {
            error = "checksum mismatch: the registration number or the secret characters are wrong";
            return false;
        }
        registration = new OperatorRegistration(country, baseChars, check, secret);
        return true;
    }

    /// <summary>Luhn mod-36 check character for <paramref name="input"/> (characters 0-9a-z).</summary>
    public static char ComputeChecksum(string input)
    {
        const int n = 36;
        int factor = 2;
        int sum = 0;
        for (int i = input.Length - 1; i >= 0; i--)
        {
            int codePoint = Alphabet.IndexOf(char.ToLowerInvariant(input[i]));
            if (codePoint < 0) throw new ArgumentException($"invalid character '{input[i]}'", nameof(input));
            int addend = factor * codePoint;
            factor = factor == 2 ? 1 : 2;
            addend = addend / n + addend % n;
            sum += addend;
        }
        int remainder = sum % n;
        return Alphabet[(n - remainder) % n];
    }

    /// <summary>Builds a valid registration from its parts (used by tests and the sandbox's demo configuration).</summary>
    public static OperatorRegistration Create(string countryCode, string baseCharacters, string secretCharacters)
    {
        var b = baseCharacters.ToLowerInvariant();
        var sct = secretCharacters.ToLowerInvariant();
        return new OperatorRegistration(countryCode.ToUpperInvariant(), b, ComputeChecksum(b + sct), sct);
    }
}
