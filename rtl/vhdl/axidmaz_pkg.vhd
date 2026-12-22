-- axidmaZero - VHDL helper package
-- Author: Leonardo Capossio - bard0 design - hello@bard0.com
-- Copyright (c) 2026 Leonardo Capossio
-- SPDX-License-Identifier: Apache-2.0
--
-- Small helpers shared by the VHDL translation of the Verilog RTL
-- (rtl/*.v stays the reference). They express Verilog idioms that VHDL
-- has no direct form for, without changing widths or wrap behaviour.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

package axidmaz_pkg is
    -- Verilog v[s] with a 1-bit index s on a 2-bit vector.
    function sel2(v : std_logic_vector(1 downto 0); s : std_logic) return std_logic;
    -- A condition as a bit (Verilog's 1-bit result of a comparison).
    function b2sl(b : boolean) return std_logic;
    -- A bit as a 1-bit unsigned, for Verilog's {{N{1'b0}}, bit} increments.
    function u1(b : std_logic) return unsigned;
    -- Verilog $clog2(n): ceil(log2(n)), 0 for n <= 1.
    function clog2(n : natural) return natural;
    -- Verilog's c ? a : b on integer constants (VHDL-2008 has no
    -- conditional expression).
    function sel_int(c : boolean; a, b : integer) return integer;
end package axidmaz_pkg;

package body axidmaz_pkg is
    function sel2(v : std_logic_vector(1 downto 0); s : std_logic) return std_logic is
    begin
        if s = '1' then
            return v(1);
        end if;
        return v(0);
    end function;

    function b2sl(b : boolean) return std_logic is
    begin
        if b then
            return '1';
        end if;
        return '0';
    end function;

    function u1(b : std_logic) return unsigned is
        variable r : unsigned(0 downto 0);
    begin
        r(0) := b;
        return r;
    end function;

    function clog2(n : natural) return natural is
        variable r : natural := 0;
        variable v : natural := 1;
    begin
        while v < n loop
            v := v * 2;
            r := r + 1;
        end loop;
        return r;
    end function;

    function sel_int(c : boolean; a, b : integer) return integer is
    begin
        if c then
            return a;
        end if;
        return b;
    end function;
end package body axidmaz_pkg;
