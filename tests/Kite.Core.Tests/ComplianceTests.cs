using Kite.Core.Compliance;

namespace Kite.Core.Tests;

public class OperatorRegistrationTests
{
    [Fact]
    public void CreatedRegistration_RoundTripsThroughParser()
    {
        var reg = OperatorRegistration.Create("ITA", "87astrdge12k", "xyz");
        Assert.True(OperatorRegistration.TryParse(reg.ToString(), out var parsed, out var error), error);
        Assert.Equal(reg, parsed);
        Assert.Equal(16, reg.PublicNumber.Length);
    }

    [Fact]
    public void WrongSecret_FailsConsistencyCheck()
    {
        var reg = OperatorRegistration.Create("ITA", "87astrdge12k", "xyz");
        var tampered = reg.PublicNumber + "-xya";
        Assert.False(OperatorRegistration.TryParse(tampered, out _, out var error));
        Assert.Contains("checksum", error);
    }

    [Theory]
    [InlineData("")]
    [InlineData("ITA87astrdge12k")]
    [InlineData("IT187astrdge12kx-abc")]
    [InlineData("ITA87astrdge12kx-ab")]
    [InlineData("ITA87astr_ge12kx-abc")]
    public void MalformedStrings_AreRejected(string text)
    {
        Assert.False(OperatorRegistration.TryParse(text, out _, out _));
    }

    [Fact]
    public void LuhnMod36_DetectsSingleCharacterChange()
    {
        const string a = "87astrdge12kxyz";
        char ca = OperatorRegistration.ComputeChecksum(a);
        for (int i = 0; i < a.Length; i++)
        {
            var chars = a.ToCharArray();
            chars[i] = chars[i] == 'z' ? 'y' : (char)(chars[i] + 1);
            if (chars[i] == ':') chars[i] = 'a';
            Assert.NotEqual(ca, OperatorRegistration.ComputeChecksum(new string(chars)));
        }
    }
}
